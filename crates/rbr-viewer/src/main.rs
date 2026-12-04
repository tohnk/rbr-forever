//! Interactive native `wgpu` stage & car viewer + NGP 7.5 driving simulator + BTB/RX stages,
//! rally stage loop, co-driver pacenotes, native `cpal` audio, 2D GPU HUD, replay recorder/player,
//! translucent ghost car, personal-best records, native Stage & Car Launcher UI, gamepad/wheel
//! input, and NGP 7.5 UDP telemetry.
//!
//! Usage:
//!   rbr-viewer <game_root> [--menu] [--stage <classic_or_btb>] [--car <sgc_or_folder>]
//!              [--physics <pack_or_dir>] [--tyre tarmac|gravel|snow] [--condition dry|damp|wet]
//!              [--camera start|chase|overview|car] [--drive] [--free-cam]
//!              [--drive-test <seconds>] [--record-replay <path>] [--replay <path>] [--ghost <path>]
//!              [--saves <dir>] [--no-audio] [--no-hud] [--no-countdown]
//!              [--telemetry-udp <addr:port>] [--list-inputs]
//!              [--width 1280] [--height 720] [--screenshot out/renders/shot.png]

mod input;
mod menu;

use std::collections::HashSet;
use std::fs;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use glam::{Mat4, Vec3};
use rbr_audio::{
    AudioEngine, ImpactAudioKind, MusicMode, ReplayAudioFrame, SurfaceAudioClass, UiSfxKind,
};
use rbr_formats::catalog::GameCatalog;
use rbr_formats::digidash::{
    DigidashLayout, MinidashLayout, load_digidash_layout, load_minidash_layout,
};
use rbr_formats::dls::{DlsCalloutNote, DlsFile};
use rbr_formats::ini::{
    CarCameraDef, CarIniData, IniDoc, TrackWeatherPreset, WeatherPresetKind,
    load_track_weather_preset, parse_cars_ini,
};
use rbr_formats::lbs::LbsFile;
use rbr_formats::pacenote::{
    NoteDirection, NoteSeverity, PaceNoteCatalog, StagePaceNoteOverrides,
    flags as pacenote_flags,
};
use rbr_formats::profile::{BindAction, ControlBindings};
use rbr_formats::replay::{
    GhoGhostFile, RPL_FLAG_SHIFT_DOWN, RPL_FLAG_SHIFT_UP, ReplayRecording, RplControlFrame,
    RplInputRecorder, RplReplayFile,
};
use rbr_formats::setup::CarSetupDoc;
use rbr_formats::vfs::{RbrVfs, read_rbz_entry};
use rbr_gameplay::{
    BannerKind, CALL_FOR_HELP_MAX_SPEED_MPS, DeterministicReplayConfig, DrivelineProjection,
    DrivelineTrack, FidelityMode, OutsideAssistanceRule, PaceNoteLink, PracticeCheckpoint,
    PracticeRewindBuffer, PracticeSector, PracticeSnapshot, REWIND_STEP_S, ReplayDrivelineCursor,
    ReplayPlayer, ReplayPose, ReplayRecorder, ReplayResetKind, ReplayTimelineSummary,
    SchoolTriggerSession, StageEvent, StagePhase, StageSession, TELEMETRY_SAMPLE_HZ,
    TelemetryHistory, TracksideTvCameraController, TvCameraFrame, UdpTelemetryBroadcaster,
    analyze_replay_timeline, format_stage_time, simulate_rpl_deterministically,
    verify_rpl_bitwise_determinism,
};
use rbr_physics::{
    CarInputs, CarPhysicsConfig, DynamicPropKind, FIXED_DT, StageCollision, StageSurface,
    SurfaceDatabase, SurfaceType, TyrePunctureState, VehicleSim, phys_to_render, render_to_phys,
    resolve_physics_for_car,
};
use rbr_render::asset_cache::{FileStamp, canonicalize_key};
use rbr_render::renderer::request_device;
use rbr_render::{
    AssetCache, Atmosphere, Camera, CameraPreset, CarLoadOptions, DEFAULT_MAX_CACHE_BYTES,
    DetachedPanelPose, DriverAnimInput, DynamicPropRenderItem, EffectSurfaceKind,
    HudBannerDisplay, HudBannerKind, HudCustomization, HudDashMode, HudNoteDirection,
    HudNoteSeverity, HudPacenoteDisplay, HudPacenoteIcon, HudPacenoteLink, HudPacenoteModifiers,
    HudPracticeBadge, HudState, HudWarnings, LoadingOverlayState, MenuHit, MenuTab, MenuTone,
    PaceNoteEditorHit, PaceNoteEditorOverlay, PaceNoteEditorRow, PauseMenuOverlay,
    PostStageResultsOverlay, REPLAY_SPEED_STEPS, RenderError, Renderer, RendererConfig,
    ReplayCameraPill, ReplayResetMarker, ReplayTheaterHit, ReplayTheaterLabels,
    ReplayTheaterOverlay, SceneData, StageLoadOptions, StartClockDisplayState,
    TELEMETRY_GRAPH_CAPACITY, TelemetryGraphOverlay, TelemetryGraphSample, TurntableCarKey,
    TurntablePose, TyreKind, VehicleLightState, WheelEffectInput, WindscreenOverlayInput,
    adapter_supports_hdr_msaa_4x, global_asset_cache, load_car_into_scene_with_cache,
    load_stage_with_cache, menu_hit_test, pacenote_editor_hit_test, pause_menu_hit_test,
    replay_theater_hit_test, replay_theater_scrub_fraction, save_png,
    spawn_stage_start_marshals_with_cache,
};
use winit::application::ApplicationHandler;
use winit::dpi::PhysicalSize;
use winit::event::{ElementState, MouseButton, MouseScrollDelta, WindowEvent};
use winit::event_loop::{ActiveEventLoop, EventLoop};
use winit::keyboard::{KeyCode, PhysicalKey};
use winit::window::{Window, WindowId};

use crate::input::{InputManager, short_key_label};
use crate::menu::{
    ActiveRunMode, LaunchSetupOverride, LauncherMenu, MenuCommand, resolve_stage_base,
    resolve_stage_spec_for_id,
};
#[cfg(test)]
use crate::menu::{
    CONTROL_KEYBIND_ROW_START, CONTROL_ROW_FIDELITY_MODE, CONTROL_ROW_HUD_DASH,
    CONTROL_ROW_HUD_MIRROR, CONTROL_ROW_HUD_PACENOTES, CONTROL_ROW_HUD_PRESET,
    CONTROL_ROW_HUD_SCALE, CONTROL_ROW_HUD_STATUS, CONTROL_ROW_HUD_TELEMETRY,
    CONTROL_ROW_HUD_TIMER, CONTROL_ROW_LANGUAGE, CONTROLS_ROW_COUNT,
};

const PAUSE_IDX_RESUME: usize = 0;
const PAUSE_IDX_RESTART: usize = 1;
const PAUSE_IDX_CFH: usize = 2;
const PAUSE_IDX_PACENOTE_EDITOR: usize = 3;
const PAUSE_IDX_PRACTICE_START: usize = 4;
const PAUSE_IDX_PRACTICE_SPLIT1: usize = 5;
const PAUSE_IDX_PRACTICE_SPLIT2: usize = 6;
const PAUSE_IDX_CONTROLS: usize = 7;
const PAUSE_IDX_LAUNCHER: usize = 8;
const PAUSE_IDX_EXIT: usize = 9;

const PAUSE_MENU_ITEMS: [&str; 10] = [
    "RESUME STAGE",
    "RESTART STAGE",
    "CALL FOR HELP (+10S)",
    "PACENOTE EDITOR [O]",
    "PRACTICE: JUMP TO START [7]",
    "PRACTICE: SPLIT 1 [8]",
    "PRACTICE: SPLIT 2 [9]",
    "CONTROLS & KEYBINDINGS",
    "STAGE & CAR LAUNCHER",
    "RETIRE / EXIT",
];

#[derive(Clone)]
struct CliArgs {
    game_root: PathBuf,
    stage: Option<String>,
    car: Option<String>,
    physics: Option<String>,
    setup_path: Option<PathBuf>,
    tyre: Option<TyreKind>,
    condition: String,
    condition_explicit: bool,
    wet_water_override: Option<bool>,
    weather: Option<WeatherPresetKind>,
    night_dusk: f32,
    camera: CameraPreset,
    tv_cam: bool,
    drive: bool,
    free_cam: bool,
    open_menu: bool,
    menu_tab: Option<MenuTab>,
    drive_test_secs: Option<f32>,
    record_replay: Option<PathBuf>,
    replay_path: Option<PathBuf>,
    ghost_path: Option<PathBuf>,
    verify_determinism: bool,
    saves_dir: PathBuf,
    no_audio: bool,
    no_hud: bool,
    no_countdown: bool,
    telemetry_udp: Option<SocketAddr>,
    list_inputs: bool,
    width: u32,
    height: u32,
    msaa_samples: u32,
    bloom_enabled: bool,
    screenshot: Option<PathBuf>,
}

fn parse_args() -> Result<CliArgs, String> {
    parse_args_from(std::env::args().skip(1))
}

fn parse_args_from<I, S>(iter: I) -> Result<CliArgs, String>
where
    I: IntoIterator<Item = S>,
    S: Into<String>,
{
    let mut args = iter.into_iter().map(Into::into);
    let Some(first) = args.next() else {
        return Err(usage());
    };
    if first == "-h" || first == "--help" {
        return Err(usage());
    }
    if first == "--list-inputs" {
        return Ok(CliArgs {
            game_root: PathBuf::new(),
            stage: None,
            car: None,
            physics: None,
            setup_path: None,
            tyre: None,
            condition: "dry".to_string(),
            condition_explicit: false,
            wet_water_override: None,
            weather: None,
            night_dusk: 0.0,
            camera: CameraPreset::Start,
            tv_cam: false,
            drive: false,
            free_cam: false,
            open_menu: false,
            menu_tab: None,
            drive_test_secs: None,
            record_replay: None,
            replay_path: None,
            ghost_path: None,
            verify_determinism: false,
            saves_dir: PathBuf::from("out/saves"),
            no_audio: true,
            no_hud: true,
            no_countdown: true,
            telemetry_udp: None,
            list_inputs: true,
            width: 1280,
            height: 720,
            msaa_samples: 4,
            bloom_enabled: true,
            screenshot: None,
        });
    }
    if first.starts_with('-') {
        return Err(format!(
            "missing required <game_root> before flag '{first}'\n\n{}",
            usage()
        ));
    }

    let game_root = PathBuf::from(first);
    let mut stage = None;
    let mut car = None;
    let mut physics = None;
    let mut setup_path = None;
    let mut tyre = None;
    let mut condition = "dry".to_string();
    let mut condition_explicit = false;
    let mut weather = None;
    let mut night_dusk = 0.0f32;
    let mut camera = CameraPreset::Start;
    let mut tv_cam = false;
    let mut drive = false;
    let mut free_cam = false;
    let mut open_menu = false;
    let mut menu_tab = None;
    let mut drive_test_secs = None;
    let mut record_replay = None;
    let mut replay_path = None;
    let mut ghost_path = None;
    let mut verify_determinism = false;
    let mut saves_dir = PathBuf::from("out/saves");
    let mut no_audio = false;
    let mut no_hud = false;
    let mut no_countdown = false;
    let mut telemetry_udp = None;
    let mut list_inputs = false;
    let mut width = 1280u32;
    let mut height = 720u32;
    let mut msaa_samples = 4u32;
    let mut bloom_enabled = true;
    let mut screenshot = None;

    while let Some(flag) = args.next() {
        match flag.as_str() {
            "--stage" => stage = Some(args.next().ok_or("--stage requires a value")?),
            "--car" => car = Some(args.next().ok_or("--car requires a value")?),
            "--physics" => physics = Some(args.next().ok_or("--physics requires a value")?),
            "--setup" => {
                setup_path = Some(PathBuf::from(
                    args.next().ok_or("--setup requires a .lsp file path")?,
                ));
            }
            "--condition" => {
                condition = args.next().ok_or("--condition requires a value")?;
                condition_explicit = true;
            }
            "--weather" => {
                let v = args.next().ok_or("--weather requires a value")?;
                let parsed = WeatherPresetKind::parse_name(&v).ok_or_else(|| {
                    format!(
                        "unknown --weather '{v}' (expected clear|cloudy|overcast|fog|heavyfog|rain|heavyrain|snow|heavysnow)"
                    )
                })?;
                weather = Some(parsed);
            }
            "--dusk" => night_dusk = 0.62,
            "--night" => night_dusk = 0.94,
            "--drive" => drive = true,
            "--free-cam" => free_cam = true,
            "--tv-cam" => tv_cam = true,
            "--menu" => open_menu = true,
            "--menu-tab" => {
                let v = args.next().ok_or("--menu-tab requires a tab name")?;
                let tab = match v.to_ascii_lowercase().as_str() {
                    "stage" => MenuTab::SingleStage,
                    "rally" | "service" => MenuTab::Rally,
                    "school" => MenuTab::School,
                    "garage" | "setup" => MenuTab::Garage,
                    "controls" | "ffb" => MenuTab::Controls,
                    "replays" | "ghosts" => MenuTab::Replays,
                    _ => {
                        return Err(format!(
                            "unknown --menu-tab '{v}' (expected stage|rally|school|garage|controls|replays)"
                        ));
                    }
                };
                menu_tab = Some(tab);
                open_menu = true;
            }
            "--no-audio" => no_audio = true,
            "--no-hud" => no_hud = true,
            "--no-countdown" => no_countdown = true,
            "--list-inputs" => list_inputs = true,
            "--record-replay" => {
                record_replay = Some(PathBuf::from(
                    args.next().ok_or("--record-replay requires a file path")?,
                ));
            }
            "--replay" => {
                replay_path = Some(PathBuf::from(
                    args.next().ok_or("--replay requires a replay file path")?,
                ));
            }
            "--ghost" => {
                ghost_path = Some(PathBuf::from(
                    args.next().ok_or("--ghost requires a replay file path")?,
                ));
            }
            "--verify-determinism" => verify_determinism = true,
            "--saves" => {
                saves_dir = PathBuf::from(args.next().ok_or("--saves requires a directory")?);
            }
            "--telemetry-udp" => {
                let v = args
                    .next()
                    .ok_or("--telemetry-udp requires <ip:port>, e.g. 127.0.0.1:6776")?;
                let addr: SocketAddr = v
                    .parse()
                    .map_err(|_| format!("invalid --telemetry-udp address '{v}'"))?;
                telemetry_udp = Some(addr);
            }
            "--drive-test" => {
                let v = args.next().ok_or("--drive-test requires seconds")?;
                let secs: f32 = v
                    .parse()
                    .map_err(|_| format!("invalid --drive-test '{v}'"))?;
                if !secs.is_finite() || secs <= 0.0 {
                    return Err(format!(
                        "invalid --drive-test '{v}' (expected finite seconds > 0)"
                    ));
                }
                drive_test_secs = Some(secs.clamp(0.1, 60.0));
                drive = true;
                no_countdown = true;
            }
            "--tyre" => {
                let v = args.next().ok_or("--tyre requires a value")?;
                tyre = Some(match v.to_ascii_lowercase().as_str() {
                    "tarmac" => TyreKind::Tarmac,
                    "gravel" => TyreKind::Gravel,
                    "snow" => TyreKind::Snow,
                    _ => return Err(format!("unknown --tyre '{v}' (expected tarmac|gravel|snow)")),
                });
            }
            "--camera" => {
                let v = args.next().ok_or("--camera requires a value")?;
                camera = CameraPreset::from_str_opt(&v).ok_or_else(|| {
                    format!("unknown --camera '{v}' (expected start|chase|overview|car)")
                })?;
            }
            "--width" => {
                let v = args.next().ok_or("--width requires a value")?;
                width = v.parse().map_err(|_| format!("invalid --width '{v}'"))?;
            }
            "--height" => {
                let v = args.next().ok_or("--height requires a value")?;
                height = v.parse().map_err(|_| format!("invalid --height '{v}'"))?;
            }
            "--msaa" => {
                let v = args.next().ok_or("--msaa requires 1 or 4")?;
                msaa_samples = match v.as_str() {
                    "1" => 1,
                    "4" => 4,
                    _ => return Err(format!("invalid --msaa '{v}' (expected 1 or 4)")),
                };
            }
            "--no-bloom" => bloom_enabled = false,
            "--screenshot" | "--out" => {
                screenshot = Some(PathBuf::from(
                    args.next().ok_or("--screenshot requires a path")?,
                ));
            }
            "-h" | "--help" => return Err(usage()),
            other => return Err(format!("unrecognized argument '{other}'\n\n{}", usage())),
        }
    }

    // If invoked with only `<game_root>` (no stage/car/replay), open the native Stage & Car Launcher!
    if !list_inputs && stage.is_none() && car.is_none() && replay_path.is_none() {
        open_menu = true;
    }

    let cli = CliArgs {
        game_root,
        stage,
        car,
        physics,
        setup_path,
        tyre,
        condition,
        condition_explicit,
        wet_water_override: None,
        weather,
        night_dusk,
        camera,
        tv_cam,
        drive,
        free_cam,
        open_menu,
        menu_tab,
        drive_test_secs,
        record_replay,
        replay_path,
        ghost_path,
        verify_determinism,
        saves_dir,
        no_audio,
        no_hud,
        no_countdown,
        telemetry_udp,
        list_inputs,
        width: width.clamp(64, 7680),
        height: height.clamp(64, 4320),
        msaa_samples,
        bloom_enabled,
        screenshot,
    };
    validate_cli_args(&cli)?;
    Ok(cli)
}

fn validate_cli_args(cli: &CliArgs) -> Result<(), String> {
    if cli.drive_test_secs.is_none()
        && let Some(rec_path) = &cli.record_replay
        && rec_path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("rpl"))
    {
        return Err(format!(
            "interactive --record-replay '{}' does not support deterministic .rpl output (use a .rbrrpl path interactively, or pass --drive-test <seconds> --record-replay {} for 300 Hz .rpl recordings)",
            rec_path.display(),
            rec_path.display()
        ));
    }
    Ok(())
}

fn usage() -> String {
    "Usage: rbr-viewer <game_root> [--menu] [--menu-tab stage|rally|school|garage|controls|replays] \
     [--stage Maps/track-10_O | Bareyo] [--car Cars/124_Abarth_RGT/124_Abarth_RGT.sgc] \
     [--physics <pack_or_dir>] [--setup <setup.lsp>] [--tyre tarmac|gravel|snow] \
     [--condition dry|damp|wet] [--weather clear|cloudy|overcast|fog|heavyfog|rain|heavyrain|snow|heavysnow] \
     [--dusk | --night] [--camera start|chase|overview|car] [--tv-cam] [--drive] [--free-cam] [--drive-test <seconds>] \
     [--record-replay out/saves/run.rbrrpl (or run.rpl with --drive-test)] [--replay <run.rbrrpl|ghost.gho|demo1.rpl>] \
     [--verify-determinism] [--ghost <pb.rbrrpl|ghost.gho>] [--saves out/saves] \
     [--no-audio] [--no-hud] [--no-countdown] [--telemetry-udp 127.0.0.1:6776] [--list-inputs] \
     [--width 1280] [--height 720] [--msaa 4|1] [--no-bloom] [--screenshot out/renders/shot.png]"
        .to_string()
}

/// Pure `Send` audio initialization parameters built on the async loader thread so `cpal::Stream`
/// inside [`AudioEngine`] is always instantiated safely on the main UI thread during commit.
#[derive(Debug, Clone)]
struct DeferredStageAudioSpec {
    game_root: PathBuf,
    car_slot: Option<usize>,
    car_name: String,
    headless: bool,
    stage_music_slot: u32,
    music_seed: u32,
    initial_gear_idx: i32,
    pause_initially: bool,
    rain_lvl: f32,
    wind_lvl: f32,
    crowd_lvl: f32,
    log_init: bool,
}

impl DeferredStageAudioSpec {
    fn instantiate(self) -> AudioEngine {
        let mut eng = AudioEngine::new_with_stage_options(
            &self.game_root,
            self.car_slot,
            &self.car_name,
            self.headless,
            self.stage_music_slot,
            self.music_seed,
        );
        if self.pause_initially {
            eng.set_vehicle_paused(true);
        }
        eng.reset_stage_audio_with_gear(self.initial_gear_idx);
        eng.set_environment_audio(self.rain_lvl, self.wind_lvl, self.crowd_lvl);
        if self.log_init {
            eprintln!(
                "Audio initialized: eng={} ({} Hz, live={}), slot={:?}, fmod_bank={:?}",
                eng.engine_bank_label,
                eng.sample_rate,
                eng.output_active,
                self.car_slot,
                eng.fmod_bank.as_ref().map(|b| (&b.bank_name, b.total_samples)),
            );
        }
        eng
    }
}

struct DrivingRig<A = Option<AudioEngine>> {
    stage_spec: String,
    car_sgc: String,
    launching_profile_name: String,
    stage_collision: StageCollision,
    sim: VehicleSim,
    session: StageSession,
    audio: A,
    telemetry: Option<UdpTelemetryBroadcaster>,
    recorder: ReplayRecorder,
    record_out_path: Option<PathBuf>,
    ghost: Option<ReplayPlayer>,
    pb_submitted: bool,
    run_attempt_token: Option<u64>,
    driveline_phys: Vec<Vec3>,
    tv_cam: TracksideTvCameraController,
    auto_shift: bool,
    manual_clutch: bool,
    dash_mode: HudDashMode,
    virtual_mirror_enabled: bool,
    digidash_layout: Arc<DigidashLayout>,
    minidash_layout: Arc<MinidashLayout>,
    prev_gear_idx: usize,
    gear_shift_timer_s: f32,
    audio_muted: bool,
    input_label: String,
    last_inputs: CarInputs,
    cam_mode: DriveCameraMode,
    smooth_cam_eye: Vec3,
    smooth_cam_target: Vec3,
    weather_preset: TrackWeatherPreset,
    night_dusk: f32,
    headlights_auto_night: bool,
    headlights_auto_weather: bool,
    prev_detached_panels: [bool; 7],
    spectator_reset_cooldown_s: f32,
    active_pacenote_voice: Option<(String, String)>,
    pacenote_catalog_reloads: usize,
    practice_rewind: PracticeRewindBuffer,
    practice_checkpoint: Option<PracticeCheckpoint>,
    telemetry_history: TelemetryHistory,
    telemetry_hud_slots: [Arc<TelemetryGraphOverlay>; 2],
    telemetry_hud_active: usize,
}

type PreparedDrivingRig = DrivingRig<Option<DeferredStageAudioSpec>>;

impl<A> DrivingRig<A> {
    /// Refreshes an unshared pre-allocated ping-pong `TelemetryGraphOverlay` slot in place
    /// (zero heap allocations per frame) and publishes it as `telemetry_hud_active`.
    fn refresh_telemetry_hud_snapshot(&mut self) {
        let inactive = self.telemetry_hud_active ^ 1;
        let target_idx = if Arc::strong_count(&self.telemetry_hud_slots[inactive]) == 1 {
            inactive
        } else if Arc::strong_count(&self.telemetry_hud_slots[self.telemetry_hud_active]) == 1 {
            self.telemetry_hud_active
        } else {
            inactive
        };
        let ov = Arc::make_mut(&mut self.telemetry_hud_slots[target_idx]);
        ov.window_s = TELEMETRY_GRAPH_CAPACITY as f32 / TELEMETRY_SAMPLE_HZ;
        ov.static_sag_01 = self.telemetry_history.static_sag_01();
        ov.tyre_optimal_temp_c = self.telemetry_history.tyre_optimal_temp_c();
        let mut count = 0usize;
        for s in self.telemetry_history.iter().take(TELEMETRY_GRAPH_CAPACITY) {
            ov.samples[count] = TelemetryGraphSample {
                throttle: s.throttle,
                brake: s.brake,
                handbrake: s.handbrake,
                steer: s.steer,
                speed_kmh: s.speed_kmh,
                rpm_ratio: s.rpm_ratio,
                max_slip_ratio: s.max_slip_ratio,
            };
            count += 1;
        }
        ov.sample_count = count;
        if let Some(latest) = self.telemetry_history.latest() {
            ov.wheel_jounce_01 = latest.wheel_jounce_01;
            ov.wheel_grounded = [
                (latest.wheel_grounded_mask & 1) != 0,
                (latest.wheel_grounded_mask & 2) != 0,
                (latest.wheel_grounded_mask & 4) != 0,
                (latest.wheel_grounded_mask & 8) != 0,
            ];
            ov.tyre_temp_c = latest.tyre_temp_c;
            ov.tyre_grip_01 = latest.tyre_grip_01;
            ov.tyre_punctured = [
                (latest.tyre_punctured_mask & 1) != 0,
                (latest.tyre_punctured_mask & 2) != 0,
                (latest.tyre_punctured_mask & 4) != 0,
                (latest.tyre_punctured_mask & 8) != 0,
            ];
        } else {
            ov.wheel_jounce_01 = ov.static_sag_01;
            ov.wheel_grounded = [true; 4];
            ov.tyre_temp_c = [45.0; 4];
            ov.tyre_grip_01 = [1.0; 4];
            ov.tyre_punctured = [false; 4];
        }
        self.telemetry_hud_active = target_idx;
    }

    fn map_audio<B>(self, f: impl FnOnce(A) -> B) -> DrivingRig<B> {
        DrivingRig {
            stage_spec: self.stage_spec,
            car_sgc: self.car_sgc,
            launching_profile_name: self.launching_profile_name,
            stage_collision: self.stage_collision,
            sim: self.sim,
            session: self.session,
            audio: f(self.audio),
            telemetry: self.telemetry,
            recorder: self.recorder,
            record_out_path: self.record_out_path,
            ghost: self.ghost,
            pb_submitted: self.pb_submitted,
            run_attempt_token: self.run_attempt_token,
            driveline_phys: self.driveline_phys,
            tv_cam: self.tv_cam,
            auto_shift: self.auto_shift,
            manual_clutch: self.manual_clutch,
            dash_mode: self.dash_mode,
            virtual_mirror_enabled: self.virtual_mirror_enabled,
            digidash_layout: self.digidash_layout,
            minidash_layout: self.minidash_layout,
            prev_gear_idx: self.prev_gear_idx,
            gear_shift_timer_s: self.gear_shift_timer_s,
            audio_muted: self.audio_muted,
            input_label: self.input_label,
            last_inputs: self.last_inputs,
            cam_mode: self.cam_mode,
            smooth_cam_eye: self.smooth_cam_eye,
            smooth_cam_target: self.smooth_cam_target,
            weather_preset: self.weather_preset,
            night_dusk: self.night_dusk,
            headlights_auto_night: self.headlights_auto_night,
            headlights_auto_weather: self.headlights_auto_weather,
            prev_detached_panels: self.prev_detached_panels,
            spectator_reset_cooldown_s: self.spectator_reset_cooldown_s,
            active_pacenote_voice: self.active_pacenote_voice,
            pacenote_catalog_reloads: self.pacenote_catalog_reloads,
            practice_rewind: self.practice_rewind,
            practice_checkpoint: self.practice_checkpoint,
            telemetry_history: self.telemetry_history,
            telemetry_hud_slots: self.telemetry_hud_slots,
            telemetry_hud_active: self.telemetry_hud_active,
        }
    }
}

struct ReplayRig<A = Option<AudioEngine>> {
    stage_name: String,
    player: ReplayPlayer,
    driveline: DrivelineTrack,
    tv_driveline_proj: Option<DrivelineProjection>,
    tv_driveline_cursor: ReplayDrivelineCursor,
    tv_cam: TracksideTvCameraController,
    audio: A,
    surface_db: SurfaceDatabase,
    prev_replay_time_s: f32,
    prev_replay_pos_r: Option<Vec3>,
    prev_replay_wheel_spin: [f32; 4],
    prev_replay_gear: u8,
    gear_shift_timer_s: f32,
    replay_just_seeked: bool,
    show_hud: bool,
    dash_mode: HudDashMode,
    clean_video: bool,
    show_restore_pill: bool,
    scrub_dragging: bool,
    scrub_was_paused: bool,
    theater_hovered: Option<ReplayTheaterHit>,
    timeline: ReplayTimelineSummary,
    last_tv_frame: Option<TvCameraFrame>,
    virtual_mirror_enabled: bool,
    digidash_layout: Arc<DigidashLayout>,
    minidash_layout: Arc<MinidashLayout>,
    audio_muted: bool,
    cam_mode: DriveCameraMode,
    smooth_cam_eye: Vec3,
    smooth_cam_target: Vec3,
    weather_preset: TrackWeatherPreset,
    night_dusk: f32,
    headlights_on: bool,
}

type PreparedReplayRig = ReplayRig<Option<DeferredStageAudioSpec>>;

impl<A> ReplayRig<A> {
    fn map_audio<B>(self, f: impl FnOnce(A) -> B) -> ReplayRig<B> {
        ReplayRig {
            stage_name: self.stage_name,
            player: self.player,
            driveline: self.driveline,
            tv_driveline_proj: self.tv_driveline_proj,
            tv_driveline_cursor: self.tv_driveline_cursor,
            tv_cam: self.tv_cam,
            audio: f(self.audio),
            surface_db: self.surface_db,
            prev_replay_time_s: self.prev_replay_time_s,
            prev_replay_pos_r: self.prev_replay_pos_r,
            prev_replay_wheel_spin: self.prev_replay_wheel_spin,
            prev_replay_gear: self.prev_replay_gear,
            gear_shift_timer_s: self.gear_shift_timer_s,
            replay_just_seeked: self.replay_just_seeked,
            show_hud: self.show_hud,
            dash_mode: self.dash_mode,
            clean_video: self.clean_video,
            show_restore_pill: self.show_restore_pill,
            scrub_dragging: self.scrub_dragging,
            scrub_was_paused: self.scrub_was_paused,
            theater_hovered: self.theater_hovered,
            timeline: self.timeline,
            last_tv_frame: self.last_tv_frame,
            virtual_mirror_enabled: self.virtual_mirror_enabled,
            digidash_layout: self.digidash_layout,
            minidash_layout: self.minidash_layout,
            audio_muted: self.audio_muted,
            cam_mode: self.cam_mode,
            smooth_cam_eye: self.smooth_cam_eye,
            smooth_cam_target: self.smooth_cam_target,
            weather_preset: self.weather_preset,
            night_dusk: self.night_dusk,
            headlights_on: self.headlights_on,
        }
    }
}

#[derive(Debug)]
enum AsyncLoadError {
    Cancelled,
    Failed(String),
}

impl From<RenderError> for AsyncLoadError {
    fn from(err: RenderError) -> Self {
        match err {
            RenderError::Cancelled => Self::Cancelled,
            other => Self::Failed(other.to_string()),
        }
    }
}

impl From<Box<dyn std::error::Error>> for AsyncLoadError {
    fn from(err: Box<dyn std::error::Error>) -> Self {
        Self::Failed(err.to_string())
    }
}

impl std::fmt::Display for AsyncLoadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Cancelled => write!(f, "load cancelled"),
            Self::Failed(msg) => write!(f, "{msg}"),
        }
    }
}

enum AsyncLoadPayload {
    Drive {
        scene: Box<SceneData>,
        rig: Option<Box<PreparedDrivingRig>>,
        from_menu_launch: bool,
    },
    Replay {
        scene: Box<SceneData>,
        replay_rig: Box<PreparedReplayRig>,
        initial_title: String,
    },
}

struct LoadProgressShared {
    progress_01: f32,
    phase_label: String,
}

impl LoadProgressShared {
    fn update(&mut self, frac: f32, label: &str) {
        if frac.is_finite() {
            self.progress_01 = self.progress_01.max(frac.clamp(0.0, 1.0));
        }
        if !label.is_empty() {
            self.phase_label.clear();
            self.phase_label.push_str(label);
        }
    }
}

enum AsyncLoadStage {
    Running {
        rx: mpsc::Receiver<Result<AsyncLoadPayload, AsyncLoadError>>,
    },
    PendingFinalize {
        payload: Box<AsyncLoadPayload>,
        painted_finalize_frame: bool,
    },
}

struct ActiveAsyncLoad {
    mode_label: String,
    stage_name: String,
    car_name: String,
    condition_label: String,
    tip_text: String,
    started_at: Instant,
    cancellable: bool,
    from_menu_launch: bool,
    is_drive_launch: bool,
    failure_prefix: &'static str,
    progress: Arc<Mutex<LoadProgressShared>>,
    cancel: Arc<AtomicBool>,
    stage: AsyncLoadStage,
}

impl ActiveAsyncLoad {
    fn to_overlay_state(&self) -> LoadingOverlayState {
        let (progress_01, phase_label) = self
            .progress
            .lock()
            .map_or((0.0, "LOADING ASSETS...".to_string()), |g| {
                (g.progress_01, g.phase_label.clone())
            });
        LoadingOverlayState {
            mode_label: self.mode_label.clone(),
            stage_name: self.stage_name.clone(),
            car_name: self.car_name.clone(),
            condition_label: self.condition_label.clone(),
            phase_label,
            progress_01,
            elapsed_s: self.started_at.elapsed().as_secs_f32(),
            cancellable: self.cancellable,
            tip_text: self.tip_text.clone(),
        }
    }
}

const LOADING_TIPS: [&str; 6] = [
    "PRESS [C] TO CYCLE CHASE, BONNET, BUMPER, COCKPIT & TRACKSIDE TV CAMERAS",
    "PRESS [TAB] TO OPEN THE LAUNCHER, GARAGE SETUP, CONTROLS & REPLAY THEATER",
    "PRESS [F] FOR CALL FOR HELP IF YOU GO OFF TRACK, OR [R] FOR A FULL STAGE RESTART",
    "PRESS [T] TO CYCLE DAYLIGHT, DUSK & NIGHT HEADLIGHT LIGHTING ON ANY STAGE",
    "PRESS [H] TO SWITCH BETWEEN FULL WRC DIGIDASH, COMPACT MINIDASH & CLEAN HUD",
    "NGP 7.5 PHYSICS RUNS AT 300 HZ WITH FULL TYRE THERMAL, WEAR & ACTIVE DIFF SIMULATION",
];

fn pick_loading_tip(seed_text: &str) -> String {
    let mut hash = 2166136261u32;
    for b in seed_text.bytes() {
        hash ^= u32::from(b);
        hash = hash.wrapping_mul(16777619);
    }
    LOADING_TIPS[(hash as usize) % LOADING_TIPS.len()].to_string()
}

fn friendly_stage_display_name(stage_spec: &str) -> String {
    let tail = stage_spec.rsplit('/').next().unwrap_or(stage_spec);
    tail.replace('_', " ").to_ascii_uppercase()
}

fn friendly_car_display_name(car_spec: &str) -> String {
    Path::new(car_spec)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or(car_spec)
        .replace('_', " ")
        .to_ascii_uppercase()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DriveCameraMode {
    Chase,
    Bonnet,
    Bumper,
    Cockpit,
    Backseat,
    TracksideHero,
    TracksideTv,
    FreeFly,
}

impl DriveCameraMode {
    const ALL: [Self; 8] = [
        Self::Chase,
        Self::Bonnet,
        Self::Bumper,
        Self::Cockpit,
        Self::Backseat,
        Self::TracksideHero,
        Self::TracksideTv,
        Self::FreeFly,
    ];

    fn index(self) -> usize {
        Self::ALL.iter().position(|&m| m == self).unwrap_or(0)
    }

    const fn next(self) -> Self {
        match self {
            Self::Chase => Self::Bonnet,
            Self::Bonnet => Self::Bumper,
            Self::Bumper => Self::Cockpit,
            Self::Cockpit => Self::Backseat,
            Self::Backseat => Self::TracksideHero,
            Self::TracksideHero => Self::TracksideTv,
            Self::TracksideTv => Self::FreeFly,
            Self::FreeFly => Self::Chase,
        }
    }

    const fn label(self) -> &'static str {
        match self {
            Self::Chase => "CHASE",
            Self::Bonnet => "BONNET",
            Self::Bumper => "BUMPER",
            Self::Cockpit => "COCKPIT",
            Self::Backseat => "CABIN",
            Self::TracksideHero => "HERO",
            Self::TracksideTv => "TV CAM",
            Self::FreeFly => "FREE",
        }
    }

    const fn is_interior(self) -> bool {
        matches!(self, Self::Bonnet | Self::Cockpit | Self::Backseat)
    }

    const fn has_windscreen(self) -> bool {
        matches!(self, Self::Cockpit | Self::Backseat)
    }

    const fn wants_virtual_mirror(self) -> bool {
        matches!(self, Self::Cockpit | Self::Bonnet | Self::Bumper)
    }

    const fn sees_physical_mirror(self) -> bool {
        matches!(
            self,
            Self::Cockpit | Self::Backseat | Self::TracksideHero | Self::FreeFly
        )
    }
}

/// Computes `(rtt_enabled, virtual_overlay_visible)` for the rearview mirror pass.
///
/// Toggling the HUD virtual mirror overlay (`I`) must NEVER disable the physical 3D cockpit
/// rearview mirror glass (`i_mirror_intglass`) when viewing inside the cabin.
const fn resolve_rearview_mirror_flags(
    cam_mode: DriveCameraMode,
    virtual_mirror_enabled: bool,
) -> (bool, bool) {
    let virtual_overlay = virtual_mirror_enabled && cam_mode.wants_virtual_mirror();
    let rtt_enabled = virtual_overlay || cam_mode.sees_physical_mirror();
    (rtt_enabled, virtual_overlay)
}

fn load_stage_tv_cameras(stage_base: &Path, driveline: &DrivelineTrack) -> TracksideTvCameraController {
    let dls = fs::read(stage_base.with_extension("dls"))
        .ok()
        .and_then(|b| DlsFile::parse(&b).ok());
    TracksideTvCameraController::from_dls_or_driveline(dls.as_ref(), driveline)
}

fn stage_surface_to_tyre(s: StageSurface) -> TyreKind {
    match s {
        StageSurface::Tarmac => TyreKind::Tarmac,
        StageSurface::Gravel => TyreKind::Gravel,
        StageSurface::Snow => TyreKind::Snow,
    }
}

const fn tyre_kind_to_stage_surface(t: TyreKind) -> StageSurface {
    match t {
        TyreKind::Tarmac => StageSurface::Tarmac,
        TyreKind::Gravel => StageSurface::Gravel,
        TyreKind::Snow => StageSurface::Snow,
    }
}

/// Steps replay playback speed scale across `[0.25x, 0.5x, 1.0x, 2.0x, 4.0x]` (`#7.10` / `RH-6`).
fn step_replay_speed(cur: f32, faster: bool) -> f32 {
    const STEPS: [f32; 5] = [0.25, 0.5, 1.0, 2.0, 4.0];
    if faster {
        STEPS
            .iter()
            .copied()
            .find(|&s| s > cur + 1e-3)
            .unwrap_or(*STEPS.last().unwrap())
    } else {
        STEPS
            .iter()
            .rev()
            .copied()
            .find(|&s| s < cur - 1e-3)
            .unwrap_or(STEPS[0])
    }
}

/// Normalizes `--car <sgc_or_folder>` (e.g. `"xsara"` or `"Cars\\xsara\\xsara.sgc"`) to a
/// canonical `"Cars/<folder>/<file>.sgc"` path so `Cars.ini` slot lookup, stock physics aliases,
/// and replay headers round-trip cleanly (`#9 DL-6`).
fn normalize_car_spec(game_root: &Path, raw_car: &str) -> String {
    let trimmed = raw_car.trim().replace('\\', "/");
    if trimmed.is_empty() {
        return trimmed;
    }
    if trimmed.to_ascii_lowercase().ends_with(".sgc") {
        return trimmed;
    }
    let cat = GameCatalog::scan(game_root);
    let leaf = trimmed.rsplit('/').next().unwrap_or(&trimmed);
    if let Some(c) = cat
        .cars
        .iter()
        .find(|c| c.folder_name.eq_ignore_ascii_case(leaf))
    {
        return c.sgc_rel_path.clone();
    }
    if let Some(c) = cat.cars.iter().find(|c| {
        Path::new(&c.sgc_rel_path)
            .file_stem()
            .and_then(|s| s.to_str())
            .is_some_and(|stem| stem.eq_ignore_ascii_case(leaf))
    }) {
        return c.sgc_rel_path.clone();
    }
    trimmed
}

/// Resolves `(ghost_car_sgc, ghost_tyre)` from a ghost replay header, matching case-insensitive
/// `.sgc` paths or `Cars.ini` slot placeholders (`slot-N` / `car-slot-N`) before falling back to
/// `fallback_car_sgc` (`#9 DL-5`).
fn resolve_ghost_car_and_tyre(
    game_root: &Path,
    header_car_path: &str,
    header_physics_pack: &str,
    fallback_car_sgc: &str,
    cli_tyre: Option<TyreKind>,
    dominant_surface: StageSurface,
) -> (String, TyreKind) {
    let norm_header = header_car_path.trim().replace('\\', "/");
    let ghost_car = if norm_header.to_ascii_lowercase().ends_with(".sgc") {
        norm_header
    } else if let Some(slot) =
        parse_slot_index(header_physics_pack).or_else(|| parse_slot_index(&norm_header))
    {
        let cat = GameCatalog::scan(game_root);
        resolve_car_sgc_for_slot(game_root, &cat, slot as u32)
    } else {
        normalize_car_spec(game_root, fallback_car_sgc)
    };
    let ghost_tyre = cli_tyre.unwrap_or_else(|| stage_surface_to_tyre(dominant_surface));
    (ghost_car, ghost_tyre)
}

fn wheel_surface_types(rig: &DrivingRig) -> [SurfaceType; 4] {
    let fallback = match rig.stage_collision.dominant_surface() {
        StageSurface::Tarmac => SurfaceType::Tarmac,
        StageSurface::Gravel => SurfaceType::Gravel,
        StageSurface::Snow => SurfaceType::Snow,
    };
    std::array::from_fn(|i| {
        let w = &rig.sim.state.wheels[i];
        if w.grounded {
            rig.stage_collision
                .surfaces()
                .material(w.surface_id)
                .surface_type
        } else {
            fallback
        }
    })
}

fn parse_slot_index(label: &str) -> Option<usize> {
    let low = label.trim().to_ascii_lowercase();
    let rest = low
        .strip_prefix("slot-")
        .or_else(|| low.strip_prefix("slot_"))
        .or_else(|| low.strip_prefix("car"))?;
    if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
        rest.parse::<usize>().ok()
    } else {
        None
    }
}

fn resolve_car_slot_from_cars_ini(game_root: &Path, car_sgc: &str) -> Option<usize> {
    let raw = fs::read(game_root.join("Cars/Cars.ini")).ok()?;
    let slots = parse_cars_ini(&IniDoc::parse_bytes(&raw));
    let needle = car_sgc.replace('\\', "/").to_ascii_lowercase();
    for s in slots {
        let mf = s.model_file.replace('\\', "/").to_ascii_lowercase();
        if mf == needle || (!mf.is_empty() && needle.ends_with(&mf)) {
            return Some(s.slot as usize);
        }
    }
    None
}

/// Builds an empty [`SceneData`] tagged with `game_root` so shipped GPU atlases (`particles.dat`,
/// `WS_Broken.dds`, `start_clock_digits.dds`, `HudIconAtlas`, `LM_Driver.ini`) upload once at
/// startup instead of starting on procedural fallbacks and refreshing on first stage launch.
fn empty_scene_for_root(game_root: &Path) -> SceneData {
    let mut scene = SceneData::new();
    scene.game_root = Some(game_root.to_path_buf());
    scene
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct WarmVfsKey {
    canon_root: PathBuf,
    root_rbz_stamps: Vec<(String, FileStamp)>,
    dir_mtimes: [Option<u128>; 3],
}

impl WarmVfsKey {
    fn dir_mtime_nanos(path: &Path) -> Option<u128> {
        fs::metadata(path)
            .ok()?
            .modified()
            .ok()?
            .duration_since(std::time::UNIX_EPOCH)
            .ok()
            .map(|d| d.as_nanos())
    }

    fn for_root(game_root: &Path) -> Self {
        let canon_root = canonicalize_key(game_root);
        let mut root_rbz_stamps: Vec<(String, FileStamp)> = Vec::new();
        if let Ok(rd) = fs::read_dir(&canon_root) {
            for entry in rd.flatten() {
                let path = entry.path();
                if path
                    .extension()
                    .and_then(|e| e.to_str())
                    .is_some_and(|e| e.eq_ignore_ascii_case("rbz"))
                    && let Some(stamp) = FileStamp::from_path(&path)
                {
                    let name = entry.file_name().to_string_lossy().to_ascii_lowercase();
                    root_rbz_stamps.push((name, stamp));
                }
            }
        }
        root_rbz_stamps.sort_by(|a, b| a.0.cmp(&b.0));
        let dir_mtimes = [
            Self::dir_mtime_nanos(&canon_root),
            Self::dir_mtime_nanos(&canon_root.join("Physics")),
            Self::dir_mtime_nanos(&canon_root.join("Maps")),
        ];
        Self {
            canon_root,
            root_rbz_stamps,
            dir_mtimes,
        }
    }
}

struct CachedGameVfs {
    key: WarmVfsKey,
    vfs: Arc<RbrVfs>,
    surfaces: Arc<SurfaceDatabase>,
}

/// Process-local warm `(RbrVfs, SurfaceDatabase)` cache owned by [`ViewerApp`] so repeated
/// stage/replay reloads skip the 11,136-file directory walk and 6 root `.rbz` mounts while
/// keeping `RbrVfs::open_game_root` pure and uncached for filesystem-mutating unit tests.
#[derive(Clone, Default)]
struct WarmVfsCache {
    inner: Arc<Mutex<Option<CachedGameVfs>>>,
}

impl WarmVfsCache {
    fn get_or_open(
        &self,
        game_root: &Path,
    ) -> Result<(Arc<RbrVfs>, Arc<SurfaceDatabase>), String> {
        let key = WarmVfsKey::for_root(game_root);
        {
            let guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(cached) = guard.as_ref()
                && cached.key == key
            {
                return Ok((Arc::clone(&cached.vfs), Arc::clone(&cached.surfaces)));
            }
        }
        let vfs = RbrVfs::open_game_root(game_root).map_err(|e| e.to_string())?;
        let surfaces = SurfaceDatabase::load_from_vfs(&vfs).map_err(|e| e.to_string())?;
        let vfs = Arc::new(vfs);
        let surfaces = Arc::new(surfaces);
        {
            let mut guard = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            *guard = Some(CachedGameVfs {
                key,
                vfs: Arc::clone(&vfs),
                surfaces: Arc::clone(&surfaces),
            });
        }
        Ok((vfs, surfaces))
    }
}

type BuiltPreparedDrivingRig = (PreparedDrivingRig, TyreKind, Option<(String, TyreKind)>);

#[allow(clippy::too_many_arguments)]
fn build_driving_rig_prepared(
    cli: &CliArgs,
    stage_stem: &str,
    car_sgc: &str,
    start_pos_render: Vec3,
    start_fwd_render: Vec3,
    pacenote_opts: Option<(&str, &str, f32)>,
    vfs_cache: Option<&WarmVfsCache>,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
) -> Result<BuiltPreparedDrivingRig, AsyncLoadError> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }
    progress(0.46, "LOADING STAGE COLLISION & SURFACES");
    let canonical_car_sgc = normalize_car_spec(&cli.game_root, car_sgc);
    let car_sgc = canonical_car_sgc.as_str();
    let stage_base = resolve_stage_base(&cli.game_root, stage_stem);
    let (vfs, surfaces) = if let Some(vc) = vfs_cache {
        vc.get_or_open(&cli.game_root)
            .map_err(AsyncLoadError::Failed)?
    } else {
        let vfs = RbrVfs::open_game_root(&cli.game_root)
            .map_err(|e| AsyncLoadError::Failed(e.to_string()))?;
        let surfaces = SurfaceDatabase::load_from_vfs(&vfs)
            .map_err(|e| AsyncLoadError::Failed(e.to_string()))?;
        (Arc::new(vfs), Arc::new(surfaces))
    };
    let mut stage_collision =
        StageCollision::load_stage(&stage_base, &cli.condition, "new", surfaces.as_ref().clone())
            .map_err(|e| AsyncLoadError::Failed(e.to_string()))?;
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }
    if let Some(wet_override) = cli.wet_water_override {
        stage_collision.set_wet_weather_active(wet_override);
    }
    let dominant = stage_collision.dominant_surface();
    let tyre_kind = cli.tyre.unwrap_or_else(|| stage_surface_to_tyre(dominant));
    let physics_surface = cli.tyre.map_or(dominant, tyre_kind_to_stage_surface);

    progress(0.55, "CONFIGURING NGP 7.5 VEHICLE PHYSICS");
    let (pack_name, pack_source) =
        resolve_physics_for_car(&cli.game_root, Some(car_sgc), cli.physics.as_deref())
            .map_err(|e| AsyncLoadError::Failed(e.to_string()))?;
    let mut car_cfg = CarPhysicsConfig::load(&vfs, &pack_name, &pack_source, physics_surface)
        .map_err(|e| AsyncLoadError::Failed(e.to_string()))?;
    if let Some(setup_path) = &cli.setup_path {
        let setup_doc = CarSetupDoc::load_from_file(setup_path)
            .map_err(|e| AsyncLoadError::Failed(e.to_string()))?;
        car_cfg.apply_setup(&setup_doc);
        eprintln!(
            "Applied car setup '{}' (brake bias {:.1}% F, front spring {:.0} N/m)",
            setup_path.display(),
            setup_doc.brake_bias_front() * 100.0,
            setup_doc.corners[0].spring_stiffness,
        );
    }
    let tyre_compound = surfaces.tyre_for_surface(physics_surface);

    let start_pos_phys = render_to_phys(start_pos_render);
    let start_fwd_phys = render_to_phys(start_fwd_render);

    let sim = VehicleSim::new(
        car_cfg,
        tyre_compound,
        &stage_collision,
        start_pos_phys,
        start_fwd_phys,
    );
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }

    progress(0.61, "LOADING DRIVELINE & CO-DRIVER PACENOTES");
    let mut session = if let Some((voice, style, lead_s)) = pacenote_opts {
        StageSession::load_for_stage_with_pacenotes(
            &cli.game_root,
            &stage_base,
            sim.state.cog_pos_phys,
            cli.no_countdown,
            Some(voice),
            Some(style),
            lead_s,
        )
    } else {
        StageSession::load_for_stage(
            &cli.game_root,
            &stage_base,
            sim.state.cog_pos_phys,
            cli.no_countdown,
        )
    };
    if let Ok(Some(overrides)) = StagePaceNoteOverrides::load_for_stage(&cli.saves_dir, stage_stem)
    {
        session.apply_pacenote_overrides(&overrides);
    }
    let driveline_phys: Vec<Vec3> = session
        .driveline
        .samples()
        .iter()
        .map(|s| s.position)
        .collect();

    let headless_audio =
        cli.no_audio || cli.screenshot.is_some() || cli.drive_test_secs.is_some() || cfg!(test);
    let car_slot = resolve_car_slot_from_cars_ini(&cli.game_root, car_sgc);
    if let Some(slot) = car_slot {
        session.set_car_index(slot as i32);
    }
    let stage_music_slot = parse_stage_slot_from_spec(stage_stem);
    let audio = if cli.no_audio && cli.drive_test_secs.is_none() {
        None
    } else {
        Some(DeferredStageAudioSpec {
            game_root: cli.game_root.clone(),
            car_slot,
            car_name: sim.config.name.clone(),
            headless: headless_audio,
            stage_music_slot,
            music_seed: stage_music_slot.wrapping_mul(29).wrapping_add(13),
            initial_gear_idx: sim.state.gear_idx as i32,
            pause_initially: cli.drive_test_secs.is_none(),
            rain_lvl: 0.0,
            wind_lvl: 0.25,
            crowd_lvl: 0.55,
            log_init: true,
        })
    };

    let telemetry = match cli.telemetry_udp {
        Some(addr) => match UdpTelemetryBroadcaster::bind(addr) {
            Ok(b) => {
                eprintln!("NGP 7.5 UDP telemetry broadcasting 664B packets to {addr}");
                Some(b)
            }
            Err(err) => {
                eprintln!("Warning: could not bind UDP telemetry socket ({err})");
                None
            }
        },
        None => None,
    };

    let (ghost, ghost_car_spec) = if let Some(gp) = &cli.ghost_path {
        match ReplayRecording::load_any_from_file(gp) {
            Ok(rec) => {
                let (gcar, gtyre) = resolve_ghost_car_and_tyre(
                    &cli.game_root,
                    &rec.header.car_path,
                    &rec.header.physics_pack,
                    car_sgc,
                    cli.tyre,
                    dominant,
                );
                eprintln!(
                    "Loaded ghost replay {}: {:.2}s ({} frames, car={}, tyre={:?})",
                    gp.display(),
                    rec.duration_s(),
                    rec.frames.len(),
                    gcar,
                    gtyre
                );
                (Some(ReplayPlayer::new(rec, false)), Some((gcar, gtyre)))
            }
            Err(err) => {
                eprintln!("Warning: could not load ghost replay {}: {err}", gp.display());
                (None, None)
            }
        }
    } else {
        (None, None)
    };

    let recorder = ReplayRecorder::new(
        stage_stem.to_string(),
        car_sgc.to_string(),
        pack_name.clone(),
    );
    let tv_cam = load_stage_tv_cameras(&stage_base, &session.driveline);

    eprintln!(
        "Physics initialized: '{}' ({:?}, {:.0} kg, {:.0} N·m, {} gears) on {:?} | Stage '{}' ({:.2} km, {} pacenotes, {} TV cams{})",
        sim.config.name,
        sim.config.drive.drivetrain,
        sim.config.mass,
        sim.config.engine.max_torque_nm,
        sim.config.drive.forward_gear_count(),
        dominant,
        session.stage_name,
        session.stage_length_m() / 1000.0,
        session.pacenotes.note_count(),
        tv_cam.zone_count(),
        if tv_cam.is_authored_dls() { " [DLS]" } else { " [AUTO]" },
    );

    let eye = start_pos_render - start_fwd_render * 5.8 + Vec3::Y * 2.1;
    let target = start_pos_render + start_fwd_render * 8.0 + Vec3::Y * 0.9;

    // Always load canonical 1280 digidash layout (`hud.rs` scales uniformly from its 368×278
    // reference canvas, preventing crushed/overlapping layouts when `--width < 1280`; `#8 RH-7`).
    let digidash_layout = Arc::new(load_digidash_layout(&cli.game_root, 1280));
    let minidash_layout = Arc::new(load_minidash_layout(&cli.game_root, 1280));
    let prev_gear_idx = sim.state.gear_idx;
    let prev_detached_panels = sim.state.damage.panel_detached;

    Ok((
        DrivingRig {
            stage_spec: stage_stem.to_string(),
            car_sgc: car_sgc.to_string(),
            launching_profile_name: String::new(),
            stage_collision,
            sim,
            session,
            audio,
            telemetry,
            recorder,
            record_out_path: cli.record_replay.clone(),
            ghost,
            pb_submitted: false,
            run_attempt_token: None,
            driveline_phys,
            tv_cam,
            auto_shift: true,
            manual_clutch: false,
            dash_mode: if cli.no_hud {
                HudDashMode::Off
            } else {
                HudDashMode::Digidash
            },
            virtual_mirror_enabled: true,
            digidash_layout,
            minidash_layout,
            prev_gear_idx,
            gear_shift_timer_s: 0.0,
            audio_muted: cli.no_audio,
            input_label: "KB".to_string(),
            last_inputs: CarInputs::default(),
            cam_mode: if cli.tv_cam {
                DriveCameraMode::TracksideTv
            } else {
                DriveCameraMode::Chase
            },
            smooth_cam_eye: eye,
            smooth_cam_target: target,
            weather_preset: TrackWeatherPreset::default_for(WeatherPresetKind::Clear, 0.0),
            night_dusk: cli.night_dusk,
            headlights_auto_night: false,
            headlights_auto_weather: false,
            prev_detached_panels,
            spectator_reset_cooldown_s: 0.0,
            active_pacenote_voice: pacenote_opts
                .map(|(voice, style, _)| (voice.to_string(), style.to_string())),
            pacenote_catalog_reloads: 0,
            practice_rewind: PracticeRewindBuffer::new(),
            practice_checkpoint: None,
            telemetry_history: TelemetryHistory::new(),
            telemetry_hud_slots: [
                Arc::new(TelemetryGraphOverlay::default()),
                Arc::new(TelemetryGraphOverlay::default()),
            ],
            telemetry_hud_active: 0,
        },
        tyre_kind,
        ghost_car_spec,
    ))
}

fn log_render_stats(renderer: &Renderer) {
    let s = renderer.last_frame_stats();
    let culled_pct = if s.total_draws > 0 {
        100.0 * (s.main_draws_culled_frustum + s.main_draws_culled_lod) as f32
            / s.total_draws as f32
    } else {
        0.0
    };
    eprintln!(
        "  [Render stats]: main={}/{} draws ({:.1}% culled: {} frustum, {} lod), tris={}, shadow_cascades={:?}",
        s.main_draws_submitted,
        s.total_draws,
        culled_pct,
        s.main_draws_culled_frustum,
        s.main_draws_culled_lod,
        s.main_tris_submitted,
        s.shadow_cascade_draws,
    );
}

fn resolve_stage_id_from_spec(stage_spec: &str) -> u32 {
    let low = stage_spec.to_ascii_lowercase();
    if let Some(pos) = low.find("track-") {
        let rest = &low[pos + 6..];
        let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
        if let Ok(id) = digits.parse::<u32>() {
            return id;
        }
    }
    0
}

fn resolve_rpl_stage_start_pose(stage_base: &Path) -> (Vec3, Vec3) {
    if rbr_formats::btb::is_btb_stage_dir(stage_base)
        && let Ok(btb) = rbr_formats::btb::BtbStage::load_metadata(stage_base)
    {
        let pos_render = Vec3::from(btb.spawn.position_render);
        let fwd_render =
            Vec3::new(btb.spawn.yaw_rad.sin(), 0.0, btb.spawn.yaw_rad.cos()).normalize_or(Vec3::Z);
        return (render_to_phys(pos_render), render_to_phys(fwd_render));
    }

    if let Ok(lbs_bytes) = fs::read(stage_base.with_extension("lbs"))
        && let Ok(lbs) = LbsFile::parse(&lbs_bytes)
        && let Some(sl) = lbs.start_location
    {
        let pos_render = Vec3::from(sl.position);
        if pos_render.is_finite() && pos_render.length() < 50_000.0 {
            let fwd_render =
                Vec3::new(sl.yaw_rad.sin(), 0.0, sl.yaw_rad.cos()).normalize_or(Vec3::Z);
            return (render_to_phys(pos_render), render_to_phys(fwd_render));
        }
    }

    // Shared fallback matching `rbr_render::stage_loader::compute_start_pose`: load `.lbs`/`.trk`
    // via `DrivelineTrack::load_for_stage`, then pick sibling `.dls` `start_m` (or `>= 25.0 m`).
    let dl = DrivelineTrack::load_for_stage(stage_base);
    let samples = dl.samples();
    if !samples.is_empty() {
        let target_dist = fs::read(stage_base.with_extension("dls"))
            .ok()
            .and_then(|b| DlsFile::parse(&b).ok())
            .and_then(|dls| dls.stage_markers().map(|m| m.start_m));
        let chosen = if let Some(d) = target_dist {
            samples
                .iter()
                .min_by(|a, b| (a.distance_m - d).abs().total_cmp(&(b.distance_m - d).abs()))
                .unwrap_or(&samples[0])
        } else {
            let idx = samples.iter().position(|p| p.distance_m >= 25.0).unwrap_or(0);
            &samples[idx]
        };
        let mut fwd_render = Vec3::new(chosen.tangent.x, 0.0, chosen.tangent.y);
        if fwd_render.length_squared() < 1e-6 && samples.len() >= 2 {
            let d = samples[1].position - samples[0].position;
            fwd_render = Vec3::new(d.x, 0.0, d.y);
        }
        let fwd_render = fwd_render.normalize_or(Vec3::Z);
        let pos_render = Vec3::new(chosen.position.x, chosen.position.z, chosen.position.y);
        return (render_to_phys(pos_render), render_to_phys(fwd_render));
    }

    (Vec3::new(0.0, 0.0, 1.0), Vec3::NEG_Y)
}

fn resolve_car_sgc_for_slot(game_root: &Path, cat: &GameCatalog, car_slot: u32) -> String {
    // 1. Consult authoritative `Cars/Cars.ini` (`[Car00]..[Car07]`) first, preserving on-disk
    //    casing from `cat.cars` when present.
    if let Ok(raw) = fs::read(game_root.join("Cars/Cars.ini")) {
        let slots = parse_cars_ini(&IniDoc::parse_bytes(&raw));
        if let Some(entry) = slots.into_iter().find(|s| s.slot == car_slot) {
            let normalized = entry.model_file.replace('\\', "/");
            if !normalized.is_empty() {
                if let Some(cat_car) = cat
                    .cars
                    .iter()
                    .find(|c| c.sgc_rel_path.eq_ignore_ascii_case(&normalized))
                {
                    return cat_car.sgc_rel_path.clone();
                }
                return normalized;
            }
        }
    }

    // 2. Fallback when `Cars/Cars.ini` is absent or omits `car_slot`: match exact stock folder
    //    names first (preventing `Citroen_Xsara_KitCar` / `LANCER_EVO_II` / `IMPREZA00` collisions),
    //    then refined substring needles.
    let slot_needles: &[&str] = match car_slot {
        0 => &["xsara", "citroen"],
        1 => &["accent", "hyundai"],
        2 => &["zr", "mg_zr", "mg"],
        3 => &["lancer_evo_vii", "evo_vii", "lancer"],
        4 => &["peugeot_206", "206", "peugeot"],
        5 => &["impreza03", "subaru03", "impreza"],
        6 => &["corolla", "toyota"],
        7 => &["impreza00", "subaru00", "impreza"],
        _ => &[],
    };
    for needle in slot_needles {
        if let Some(car) = cat
            .cars
            .iter()
            .find(|c| c.folder_name.eq_ignore_ascii_case(needle))
        {
            return car.sgc_rel_path.clone();
        }
    }
    for needle in slot_needles {
        if let Some(car) = cat.cars.iter().find(|c| {
            c.folder_name.to_ascii_lowercase().contains(needle)
                || c.sgc_rel_path.to_ascii_lowercase().contains(needle)
        }) {
            return car.sgc_rel_path.clone();
        }
    }
    cat.cars
        .first()
        .map_or_else(|| "Cars/XSARA/XSARA.sgc".to_string(), |c| c.sgc_rel_path.clone())
}

fn load_rpl_file_or_rbz(
    game_root: &Path,
    replay_path: &Path,
) -> Result<RplReplayFile, Box<dyn std::error::Error>> {
    if replay_path.is_file() {
        let bytes = fs::read(replay_path)?;
        return Ok(RplReplayFile::parse(&bytes)?);
    }
    let ghosts_rbz = game_root.join("ghosts.rbz");
    if ghosts_rbz.is_file() {
        let entry = replay_path.to_string_lossy().replace('\\', "/");
        if let Ok(bytes) = read_rbz_entry(&ghosts_rbz, &entry) {
            return Ok(RplReplayFile::parse(&bytes)?);
        }
        let alt = format!("Ghosts/{}", entry.trim_start_matches("Ghosts/"));
        if let Ok(bytes) = read_rbz_entry(&ghosts_rbz, &alt) {
            return Ok(RplReplayFile::parse(&bytes)?);
        }
    }
    Err(format!(
        "could not find .rpl replay '{}' on disk or inside ghosts.rbz",
        replay_path.display()
    )
    .into())
}

fn resolve_rpl_condition<'a>(cli: &'a CliArgs, rpl: &RplReplayFile) -> &'a str {
    if cli.condition_explicit {
        cli.condition.as_str()
    } else {
        rpl.condition_name()
    }
}

fn resolve_rpl_wet_water(cli: &CliArgs, rpl: &RplReplayFile) -> bool {
    let rpl_condition = resolve_rpl_condition(cli, rpl);
    if cli.condition_explicit || cli.weather.is_some() {
        rpl_condition.eq_ignore_ascii_case("wet")
            || matches!(cli.weather, Some(WeatherPresetKind::HeavyRain))
    } else {
        rpl.wet_water_active()
    }
}

fn resolve_drive_wet_water(cli: &CliArgs, weather_preset: &TrackWeatherPreset) -> bool {
    cli.wet_water_override.unwrap_or_else(|| {
        cli.condition.eq_ignore_ascii_case("wet")
            || matches!(weather_preset.kind, WeatherPresetKind::HeavyRain)
    })
}

/// Sanitizes startup CLI overrides before executing any menu-driven drive or replay launch so
/// command-line `--stage`/`--car`/`--physics`/`--setup`/`--tyre`/`--weather`/`--condition`
/// flags never poison subsequent items chosen inside the launcher UI.
fn sanitize_cli_for_menu_launch(base: &CliArgs) -> CliArgs {
    let mut next = base.clone();
    next.stage = None;
    next.car = None;
    next.physics = None;
    next.setup_path = None;
    next.tyre = None;
    next.condition = "dry".to_string();
    next.condition_explicit = false;
    next.wet_water_override = None;
    next.weather = None;
    next.night_dusk = 0.0;
    next.verify_determinism = false;
    next.tv_cam = false;
    next.record_replay = None;
    next.replay_path = None;
    next.ghost_path = None;
    next
}

fn apply_launch_drive_to_cli(
    base_cli: &CliArgs,
    stage_spec: String,
    car_sgc: String,
    condition: String,
    wet_water_override: Option<bool>,
    countdown: bool,
    ghost_replay: Option<PathBuf>,
) -> CliArgs {
    let mut next_cli = base_cli.clone();
    next_cli.stage = Some(stage_spec);
    next_cli.car = Some(car_sgc);
    next_cli.condition = condition;
    next_cli.wet_water_override = wet_water_override;
    next_cli.no_countdown = !countdown;
    next_cli.drive = true;
    next_cli.ghost_path = ghost_replay;
    next_cli
}

fn build_rpl_ghost_drive_command(
    rcli: &CliArgs,
    rpl: &RplReplayFile,
    rec: ReplayRecording,
    player_car_sgc: String,
    countdown: bool,
    setup_override: Option<LaunchSetupOverride>,
) -> MenuCommand {
    let resolved_cond = resolve_rpl_condition(rcli, rpl).to_string();
    let resolved_wet_water = resolve_rpl_wet_water(rcli, rpl);
    MenuCommand::LaunchDrive {
        stage_spec: rec.header.stage_spec.clone(),
        car_sgc: player_car_sgc,
        condition: resolved_cond,
        wet_water_override: Some(resolved_wet_water),
        countdown,
        ghost_replay: None,
        ghost_recording: Some(Box::new(rec)),
        setup_override,
        initial_damage: None,
    }
}

fn resimulate_rpl_to_recording(
    cli: &CliArgs,
    rpl: &RplReplayFile,
    label: &str,
) -> Result<ReplayRecording, Box<dyn std::error::Error>> {
    resimulate_rpl_to_recording_with_vfs(cli, rpl, label, None)
}

fn resimulate_rpl_to_recording_with_vfs(
    cli: &CliArgs,
    rpl: &RplReplayFile,
    label: &str,
    vfs_cache: Option<&WarmVfsCache>,
) -> Result<ReplayRecording, Box<dyn std::error::Error>> {
    let cat = GameCatalog::scan(&cli.game_root);
    let stage_spec = if let Some(st) = &cli.stage {
        st.clone()
    } else if rpl.stage_id > 0 {
        resolve_stage_spec_for_id(&cat, rpl.stage_id)
    } else {
        cat.stages
            .first()
            .map_or_else(|| "Maps/track-10_O".to_string(), |s| s.spec.clone())
    };
    let car_sgc = cli
        .car
        .as_deref()
        .map(|c| normalize_car_spec(&cli.game_root, c))
        .unwrap_or_else(|| resolve_car_sgc_for_slot(&cli.game_root, &cat, rpl.car_slot));

    let (vfs, surfaces) = if let Some(vc) = vfs_cache {
        vc.get_or_open(&cli.game_root)
            .map_err(|e| -> Box<dyn std::error::Error> { e.into() })?
    } else {
        let vfs = RbrVfs::open_game_root(&cli.game_root)?;
        let surfaces = SurfaceDatabase::load_from_vfs(&vfs)?;
        (Arc::new(vfs), Arc::new(surfaces))
    };
    let stage_base = resolve_stage_base(&cli.game_root, &stage_spec);
    let rpl_condition = resolve_rpl_condition(cli, rpl);
    let mut stage_collision =
        StageCollision::load_stage(&stage_base, rpl_condition, "new", surfaces.as_ref().clone())?;
    stage_collision.set_wet_weather_active(resolve_rpl_wet_water(cli, rpl));
    let dominant = stage_collision.dominant_surface();
    let (pack_name, pack_source) =
        resolve_physics_for_car(&cli.game_root, Some(&car_sgc), cli.physics.as_deref())?;
    let mut car_cfg = CarPhysicsConfig::load(&vfs, &pack_name, &pack_source, dominant)?;
    if let Some(setup_path) = &cli.setup_path {
        let setup_doc = CarSetupDoc::load_from_file(setup_path)?;
        car_cfg.apply_setup(&setup_doc);
    }
    let tyre = surfaces.tyre_for_surface(dominant);
    let (start_pos_phys, start_fwd_phys) = resolve_rpl_stage_start_pose(&stage_base);

    let mut cfg = DeterministicReplayConfig::new(&stage_spec, &car_sgc, &pack_name);
    let is_snow = cli
        .tyre
        .map_or(dominant == StageSurface::Snow, |t| t == TyreKind::Snow);
    let weather_preset = resolve_stage_weather_preset(
        &cli.game_root,
        &stage_spec,
        cli.weather,
        rpl_condition,
        is_snow,
    );
    let (road_wet, temp_off_k) = weather_physics_conditions(&weather_preset);
    cfg.road_wetness = road_wet;
    cfg.ambient_temp_offset_k = temp_off_k;
    let dl = DrivelineTrack::load_for_stage(&stage_base);
    if !dl.is_empty() {
        cfg.driveline = Some(dl);
    }
    if cli.verify_determinism {
        let report = verify_rpl_bitwise_determinism(
            rpl,
            &stage_collision,
            &car_cfg,
            tyre,
            start_pos_phys,
            start_fwd_phys,
            &cfg,
        );
        eprintln!(
            "Deterministic .rpl verification '{label}' (v{}, {} Hz, {}x{}={} steps, {:.2}s): dist={:.1}m, vmax={:.1} km/h, shifts={}, setup={}, hash=0x{:016x}, bitwise_identical={}, bytes_identical={}",
            rpl.version,
            report.run_a.input_hz,
            report.run_a.input_frames_simulated,
            report.run_a.substeps_per_input,
            report.run_a.physics_steps_simulated,
            report.run_a.duration_s,
            report.run_a.distance_traveled_m,
            report.run_a.max_speed_kmh,
            report.run_a.shift_events,
            report.run_a.applied_embedded_setup,
            report.run_a.trajectory_hash_u64,
            report.bitwise_identical,
            report.encoded_bytes_identical,
        );
        if !report.bitwise_identical || !report.encoded_bytes_identical {
            return Err("determinism verification failed: repeated runs diverged!".into());
        }
        Ok(report.recording)
    } else {
        let res = simulate_rpl_deterministically(
            rpl,
            &stage_collision,
            &car_cfg,
            tyre,
            start_pos_phys,
            start_fwd_phys,
            &cfg,
        );
        eprintln!(
            "Re-simulated .rpl '{label}' (v{}, {} Hz, {} steps, {:.2}s): dist={:.1}m, vmax={:.1} km/h, shifts={}, hash=0x{:016x}",
            rpl.version,
            res.summary.input_hz,
            res.summary.physics_steps_simulated,
            res.summary.duration_s,
            res.summary.distance_traveled_m,
            res.summary.max_speed_kmh,
            res.summary.shift_events,
            res.summary.trajectory_hash_u64,
        );
        Ok(res.recording)
    }
}

fn build_replay_scene_and_rig_prepared(
    cli: &CliArgs,
    replay_path: &Path,
    asset_cache: &AssetCache,
    vfs_cache: Option<&WarmVfsCache>,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
) -> Result<(SceneData, PreparedReplayRig), AsyncLoadError> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }
    let label = replay_path.display().to_string();
    let is_rpl = replay_path
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("rpl"));
    let (rec, resolved_condition) = if is_rpl {
        progress(0.05, "PARSING RETAIL .RPL REPLAY");
        let rpl = load_rpl_file_or_rbz(&cli.game_root, replay_path)?;
        if is_cancelled() {
            return Err(AsyncLoadError::Cancelled);
        }
        let cond = resolve_rpl_condition(cli, &rpl).to_string();
        progress(0.12, "SIMULATING 300 HZ DETERMINISTIC .RPL");
        let rec = resimulate_rpl_to_recording_with_vfs(cli, &rpl, &label, vfs_cache)?;
        if is_cancelled() {
            return Err(AsyncLoadError::Cancelled);
        }
        (rec, cond)
    } else {
        progress(0.08, "READING REPLAY RECORDING");
        (
            ReplayRecording::load_any_from_file(replay_path)
                .map_err(|e| AsyncLoadError::Failed(e.to_string()))?,
            cli.condition.clone(),
        )
    };
    build_replay_scene_from_recording_prepared(
        cli,
        rec,
        &label,
        &resolved_condition,
        asset_cache,
        vfs_cache,
        &mut |p, msg| progress(0.24 + p * 0.70, msg),
        cancel,
    )
}

fn build_replay_scene_and_rig(
    cli: &CliArgs,
    replay_path: &Path,
) -> Result<(SceneData, ReplayRig), Box<dyn std::error::Error>> {
    let (scene, prep) = build_replay_scene_and_rig_prepared(
        cli,
        replay_path,
        global_asset_cache(),
        None,
        &mut |_, _| {},
        None,
    )
    .map_err(|e| -> Box<dyn std::error::Error> { e.to_string().into() })?;
    let rig = prep.map_audio(|spec| spec.map(DeferredStageAudioSpec::instantiate));
    Ok((scene, rig))
}

/// Extracts a numeric stage slot (`0..99`) from a stage spec (`Maps/track-41_O`, `stage-41`, etc.)
/// or hashes the spec name deterministically for `[MUSICPC::REPLAY]` selection (`RBR!0x004b4760`).
fn parse_stage_slot_from_spec(stage_spec: &str) -> u32 {
    let lower = stage_spec.to_ascii_lowercase();
    for prefix in ["track-", "stage-"] {
        if let Some(pos) = lower.find(prefix) {
            let digits: String = lower[pos + prefix.len()..]
                .chars()
                .take_while(|c| c.is_ascii_digit())
                .collect();
            if let Ok(id) = digits.parse::<u32>() {
                return id % 100;
            }
        }
    }
    let mut hash = 2166136261u32;
    for b in lower.bytes() {
        hash ^= u32::from(b);
        hash = hash.wrapping_mul(16777619);
    }
    hash % 100
}

/// Computes per-wheel linear tread speeds (km/h) from wheel spin angles. During live playback
/// `ReplayPlayer` supplies `pose.unwrapped_wheel_spin` (`unwrapped_spin = true`), measuring the
/// exact same canonical cumulative wheel trajectory used for rendering even across skipped frames.
#[allow(clippy::too_many_arguments)]
fn compute_replay_wheel_speeds_kmh(
    prev_spin: [f32; 4],
    cur_spin: [f32; 4],
    dt_s: f32,
    fallback_speed_kmh: f32,
    gear_idx: u8,
    unwrapped_spin: bool,
    signed_motion_hint: Option<f32>,
    wheel_braked: [bool; 4],
) -> [f32; 4] {
    if !dt_s.is_finite() || dt_s <= 1e-4 {
        return [fallback_speed_kmh.abs().clamp(0.0, 350.0); 4];
    }
    std::array::from_fn(|i| {
        let delta = rbr_formats::replay::unwrap_replay_wheel_delta(
            prev_spin[i],
            cur_spin[i],
            fallback_speed_kmh,
            gear_idx,
            dt_s,
            unwrapped_spin,
            signed_motion_hint,
            wheel_braked[i],
        );
        ((delta.abs() / dt_s) * 0.315 * 3.6).clamp(0.0, 350.0)
    })
}

/// Resolves `(car_sgc_path, audio_car_slot, audio_car_name)` for replay loading.
///
/// When an explicit `--car` CLI override is provided, any placeholder slot (`slot-6`, `car-slot-6`)
/// in the replay header is cleared so the overridden car's own `Cars.ini` slot and bank govern audio.
fn resolve_replay_audio_identity(
    game_root: &Path,
    cli_car: Option<&str>,
    header_car_path: &str,
    header_physics_pack: &str,
) -> (String, Option<usize>, String) {
    if let Some(override_car) = cli_car {
        let car_path = normalize_car_spec(game_root, override_car);
        let slot = resolve_car_slot_from_cars_ini(game_root, &car_path);
        let audio_name = Path::new(&car_path)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or(&car_path)
            .to_string();
        return (car_path, slot, audio_name);
    }

    let mut replay_car_slot =
        parse_slot_index(header_physics_pack).or_else(|| parse_slot_index(header_car_path));
    let car_path = if !header_car_path.to_ascii_lowercase().ends_with(".sgc") {
        let cat = GameCatalog::scan(game_root);
        let slot_sgc = replay_car_slot.and_then(|slot_idx| {
            let raw = fs::read(game_root.join("Cars/Cars.ini")).ok()?;
            let slots = parse_cars_ini(&IniDoc::parse_bytes(&raw));
            slots
                .into_iter()
                .find(|s| s.slot as usize == slot_idx)
                .map(|s| s.model_file.replace('\\', "/"))
        });
        slot_sgc.unwrap_or_else(|| {
            cat.cars
                .first()
                .map_or_else(|| "Cars/XSARA/XSARA.sgc".to_string(), |c| c.sgc_rel_path.clone())
        })
    } else {
        header_car_path.to_string()
    };
    if replay_car_slot.is_none() {
        replay_car_slot = resolve_car_slot_from_cars_ini(game_root, &car_path);
    }
    let replay_audio_car_name = if parse_slot_index(header_physics_pack).is_some()
        || header_physics_pack.trim().is_empty()
    {
        Path::new(&car_path)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or(header_physics_pack)
            .to_string()
    } else {
        header_physics_pack.to_string()
    };
    (car_path, replay_car_slot, replay_audio_car_name)
}

#[cfg(test)]
fn build_replay_scene_from_recording(
    cli: &CliArgs,
    rec: ReplayRecording,
    label: &str,
    stage_condition: &str,
) -> Result<(SceneData, ReplayRig), Box<dyn std::error::Error>> {
    let (scene, prep) = build_replay_scene_from_recording_prepared(
        cli,
        rec,
        label,
        stage_condition,
        global_asset_cache(),
        None,
        &mut |_, _| {},
        None,
    )
    .map_err(|e| -> Box<dyn std::error::Error> { e.to_string().into() })?;
    let rig = prep.map_audio(|spec| spec.map(DeferredStageAudioSpec::instantiate));
    Ok((scene, rig))
}

#[allow(clippy::too_many_arguments)]
fn build_replay_scene_from_recording_prepared(
    cli: &CliArgs,
    mut rec: ReplayRecording,
    label: &str,
    stage_condition: &str,
    asset_cache: &AssetCache,
    vfs_cache: Option<&WarmVfsCache>,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
) -> Result<(SceneData, PreparedReplayRig), AsyncLoadError> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }
    // Resolve `stage-<id>` / `car-slot-<n>` placeholders emitted by standalone `.gho` files!
    if let Some(id_str) = rec.header.stage_spec.strip_prefix("stage-")
        && let Ok(stage_id) = id_str.parse::<u32>()
    {
        let cat = GameCatalog::scan(&cli.game_root);
        rec.header.stage_spec = resolve_stage_spec_for_id(&cat, stage_id);
    }
    if let Some(cli_stage) = &cli.stage {
        rec.header.stage_spec = cli_stage.clone();
    }
    let (resolved_car_path, replay_car_slot, replay_audio_car_name) = resolve_replay_audio_identity(
        &cli.game_root,
        cli.car.as_deref(),
        &rec.header.car_path,
        &rec.header.physics_pack,
    );
    rec.header.car_path = resolved_car_path;

    eprintln!(
        "Loaded replay '{label}': stage='{}', car='{}', audio_car='{}' (slot={replay_car_slot:?}), duration={:.2}s ({} frames)",
        rec.header.stage_spec,
        rec.header.car_path,
        replay_audio_car_name,
        rec.duration_s(),
        rec.frames.len()
    );

    let mut stage_opts = StageLoadOptions::new(&rec.header.stage_spec);
    stage_opts.condition = stage_condition.to_string();
    let mut scene = load_stage_with_cache(
        &cli.game_root,
        &stage_opts,
        &mut |p, msg| progress(p * 0.50, msg),
        cancel,
        asset_cache,
    )?;
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }

    progress(0.55, "LOADING REPLAY SURFACE & WEATHER");
    let stage_base = resolve_stage_base(&cli.game_root, &rec.header.stage_spec);
    let surface_db = vfs_cache
        .and_then(|vc| vc.get_or_open(&cli.game_root).ok())
        .map(|(_, s)| s.as_ref().clone())
        .unwrap_or_else(|| {
            SurfaceDatabase::load_from_game_root(&cli.game_root).unwrap_or_default()
        });
    let stage_collision =
        StageCollision::load_stage(&stage_base, stage_condition, "new", surface_db.clone()).ok();
    let dominant_surface = stage_collision
        .as_ref()
        .map_or(StageSurface::Tarmac, StageCollision::dominant_surface);
    let chosen_tyre = cli
        .tyre
        .unwrap_or_else(|| stage_surface_to_tyre(dominant_surface));
    let is_snow = chosen_tyre == TyreKind::Snow;
    let weather_preset = resolve_stage_weather_preset(
        &cli.game_root,
        &rec.header.stage_spec,
        cli.weather,
        stage_condition,
        is_snow,
    );
    scene.atmosphere = Atmosphere::from_weather_preset(&weather_preset);
    scene.atmosphere.night_dusk_factor = cli.night_dusk;
    let headlights_on = cli.night_dusk >= 0.45
        || stage_condition.eq_ignore_ascii_case("wet")
        || weather_preset_wants_headlights(weather_preset.kind);

    let mut car_opts = CarLoadOptions::new(&rec.header.car_path);
    car_opts.tyre = chosen_tyre;
    car_opts.dynamic_car = true;
    load_car_into_scene_with_cache(
        &cli.game_root,
        &car_opts,
        &mut scene,
        &mut |p, msg| progress(0.62 + p * 0.24, msg),
        cancel,
        asset_cache,
    )?;
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }

    progress(0.88, "LOADING TRACKSIDE TV CAMERAS & MARSHALS");
    let _marshals = spawn_stage_start_marshals_with_cache(
        &cli.game_root,
        &mut scene,
        |x, z, fallback_y| {
            if let Some(col) = stage_collision.as_ref()
                && let Some(hit) = col.ground_below(x, z, fallback_y + 4.0)
            {
                hit.position.z
            } else {
                fallback_y
            }
        },
        asset_cache,
    );

    let sess_for_dl = StageSession::load_for_stage(
        &cli.game_root,
        &stage_base,
        render_to_phys(scene.start_pose.position),
        true,
    );
    let tv_cam = load_stage_tv_cameras(&stage_base, &sess_for_dl.driveline);
    let driveline = sess_for_dl.driveline;

    let replay_stage_slot = parse_stage_slot_from_spec(&rec.header.stage_spec);
    let replay_music_seed = replay_stage_slot
        .wrapping_mul(31)
        .wrapping_add(rec.frames.len() as u32)
        .wrapping_add(7);
    let init_gear = rec.frames.first().map_or(2, |f| f.gear_idx);
    let rain_lvl = if weather_preset.kind.is_rain() {
        weather_preset.precipitation_intensity
    } else {
        0.0
    };
    let wind_lvl = 0.25 + 0.50 * weather_preset.precipitation_intensity;
    // Skip creating an unused headless `AudioEngine` on static `--replay --screenshot` renders.
    let audio = if cli.no_audio || cli.screenshot.is_some() {
        None
    } else {
        Some(DeferredStageAudioSpec {
            game_root: cli.game_root.clone(),
            car_slot: replay_car_slot,
            car_name: replay_audio_car_name,
            headless: cfg!(test),
            stage_music_slot: replay_stage_slot,
            music_seed: replay_music_seed,
            initial_gear_idx: i32::from(init_gear),
            pause_initially: true,
            rain_lvl,
            wind_lvl,
            crowd_lvl: 0.55,
            log_init: false,
        })
    };

    let stage_name = rec
        .header
        .stage_spec
        .rsplit('/')
        .next()
        .unwrap_or(&rec.header.stage_spec)
        .to_string();

    let eye = scene.start_pose.position - scene.start_pose.forward * 6.0 + Vec3::Y * 2.2;
    let target = scene.start_pose.position + scene.start_pose.forward * 6.0 + Vec3::Y * 0.9;

    let digidash_layout = Arc::new(load_digidash_layout(&cli.game_root, 1280));
    let minidash_layout = Arc::new(load_minidash_layout(&cli.game_root, 1280));
    let timeline = analyze_replay_timeline(&rec, &driveline, Some(&sess_for_dl.markers));

    Ok((
        scene,
        ReplayRig {
            stage_name,
            player: ReplayPlayer::new(rec, true),
            driveline,
            tv_driveline_proj: None,
            tv_driveline_cursor: ReplayDrivelineCursor::default(),
            tv_cam,
            audio,
            surface_db,
            prev_replay_time_s: 0.0,
            prev_replay_pos_r: None,
            prev_replay_wheel_spin: [0.0; 4],
            prev_replay_gear: init_gear,
            gear_shift_timer_s: 0.0,
            weather_preset,
            night_dusk: cli.night_dusk,
            headlights_on,
            replay_just_seeked: true,
            show_hud: !cli.no_hud,
            dash_mode: if cli.no_hud {
                HudDashMode::Off
            } else {
                HudDashMode::Digidash
            },
            clean_video: false,
            show_restore_pill: false,
            scrub_dragging: false,
            scrub_was_paused: false,
            theater_hovered: None,
            timeline,
            last_tv_frame: None,
            virtual_mirror_enabled: true,
            digidash_layout,
            minidash_layout,
            audio_muted: cli.no_audio,
            cam_mode: if cli.tv_cam {
                DriveCameraMode::TracksideTv
            } else {
                DriveCameraMode::Chase
            },
            smooth_cam_eye: eye,
            smooth_cam_target: target,
        },
    ))
}

#[cfg(test)]
fn build_hud_state(
    rig: &DrivingRig,
    pause_menu: Option<PauseMenuOverlay>,
    stage_results: Option<PostStageResultsOverlay>,
    school_prompt: Option<String>,
    bindings: &ControlBindings,
) -> HudState {
    build_hud_state_localized(rig, pause_menu, stage_results, school_prompt, bindings, None)
}

fn build_hud_state_localized(
    rig: &DrivingRig,
    pause_menu: Option<PauseMenuOverlay>,
    stage_results: Option<PostStageResultsOverlay>,
    school_prompt: Option<String>,
    bindings: &ControlBindings,
    menu: Option<&LauncherMenu>,
) -> HudState {
    let st = &rig.sim.state;
    let sess = &rig.session;
    let cfh_key_label = short_key_label(bindings.get(BindAction::CallForHelp));
    let spare_tyre_key_label = short_key_label(bindings.get(BindAction::SpareTyre));
    let ignition_key_label = short_key_label(bindings.get(BindAction::IgnitionStarter));

    let pacenote = sess.display_pacenote().map(|pn| {
        let severity = match pn.severity {
            NoteSeverity::HairpinOrTight => HudNoteSeverity::HairpinOrTight,
            NoteSeverity::Medium => HudNoteSeverity::Medium,
            NoteSeverity::Fast => HudNoteSeverity::Fast,
            NoteSeverity::Hazard => HudNoteSeverity::Hazard,
            NoteSeverity::Info => HudNoteSeverity::Info,
        };
        let direction = match pn.direction {
            NoteDirection::Left => HudNoteDirection::Left,
            NoteDirection::Right => HudNoteDirection::Right,
            NoteDirection::Straight => HudNoteDirection::Straight,
            NoteDirection::None => HudNoteDirection::None,
        };
        let icon = HudPacenoteIcon::infer(
            Some(pn.note_id),
            &pn.short_code,
            &pn.label,
            severity,
            direction,
        );
        let next_link = pn.next_link.map(|link| match link {
            PaceNoteLink::Into => HudPacenoteLink::Into,
            PaceNoteLink::Onto => HudPacenoteLink::Onto,
            PaceNoteLink::And => HudPacenoteLink::And,
        });
        HudPacenoteDisplay {
            note_id: Some(pn.note_id),
            short_code: pn.short_code,
            label: pn.label,
            distance_ahead_m: pn.distance_ahead_m,
            next_gap_m: pn.next_gap_m,
            severity,
            direction,
            icon: Some(icon),
            modifiers: HudPacenoteModifiers::from_dls_flags(pn.flags),
            next_link,
        }
    });

    let banner = sess.banner.as_ref().map(|b| {
        if let Some(m) = menu {
            m.localize_stage_banner(b)
        } else {
            HudBannerDisplay {
                title: b.title.clone(),
                subtitle: b.subtitle.clone(),
                kind: match b.kind {
                    BannerKind::Countdown => HudBannerKind::Countdown,
                    BannerKind::Go => HudBannerKind::Go,
                    BannerKind::Split => HudBannerKind::Split,
                    BannerKind::Finish => HudBannerKind::Finish,
                    BannerKind::Warning => HudBannerKind::Warning,
                },
            }
        }
    });

    let penalty_text = if sess.penalties_s > 0.0 {
        Some(format!("+{:.0}S PEN", sess.penalties_s))
    } else {
        None
    };

    let audio_label = if rig.audio_muted {
        "MUTE".to_string()
    } else if rig
        .audio
        .as_ref()
        .is_some_and(|a| a.output_active && a.fmod_bank.is_some())
    {
        "FMOD".to_string()
    } else if rig.audio.as_ref().is_some_and(|a| a.output_active) {
        "LIVE".to_string()
    } else {
        "OFF".to_string()
    };

    let engine_temp_c = (st.engine_coolant_temp_k - 273.15).clamp(40.0, 140.0);
    let distance_driven_m = (sess.stage_length_m() - sess.distance_to_finish_m()).max(0.0);
    let warnings = HudWarnings {
        coolant_hot: engine_temp_c >= 108.0,
        radiator: st.damage.radiator_damage > 0.25
            || st.damage.engine_health < 0.70
            || st.hydrolocked,
        headlights: st.headlights_on,
        gearbox: st.damage.clutch_health < 0.65
            || st.gearbox_health < 0.70
            || st.clutch_thermal_fade > 0.12
            || st.stalled,
        turbo: st.damage.turbo_damage > 0.25 || st.turbo_spool > 0.92,
        handbrake: rig.last_inputs.handbrake > 0.20,
    };
    let mechanical_alert = if st.hydrolocked {
        Some("ENGINE HYDROLOCKED - DEEP WATER IMMERSION!".to_string())
    } else if st.any_puncture {
        const LABELS: [&str; 4] = ["LF", "RF", "LB", "RB"];
        let mut flat_tags = Vec::new();
        for (i, w) in st.wheels.iter().enumerate() {
            if w.puncture_state != TyrePunctureState::Intact {
                flat_tags.push(LABELS[i]);
            }
        }
        let tags = flat_tags.join("/");
        if st.spare_wheels_remaining > 0 {
            Some(format!(
                "PUNCTURE [{tags}] - STOP (<4 KM/H) & PRESS [{spare_tyre_key_label}] CHANGE TYRE (+90S) | SPARES:{}",
                st.spare_wheels_remaining
            ))
        } else {
            Some(format!("FLAT TYRE [{tags}] - NO SPARE WHEELS REMAINING!"))
        }
    } else if !st.damage.is_engine_alive() {
        Some("ENGINE DESTROYED - CANNOT RESTART".to_string())
    } else if st.stalled {
        Some(format!(
            "ENGINE STALLED - HOLD [{ignition_key_label}] IGNITION STARTER"
        ))
    } else if st.clutch_thermal_fade > 0.15 {
        Some(format!(
            "CLUTCH OVERHEATING ({:.0}C) - RELEASE CLUTCH!",
            st.clutch_temp_k - 273.15
        ))
    } else if st.water_intake_load > 0.25 {
        Some("DEEP WATER - ENGINE INTAKE FLOODING!".to_string())
    } else {
        school_prompt
    };
    let hud_config = menu.map_or_else(HudCustomization::default, |m| m.hud_config);
    let (_, virtual_mirror_active) = resolve_rearview_mirror_flags(
        rig.cam_mode,
        rig.virtual_mirror_enabled && hud_config.show_virtual_mirror,
    );
    let telemetry_graph = if hud_config.show_telemetry_graph {
        Some(Arc::clone(&rig.telemetry_hud_slots[rig.telemetry_hud_active]))
    } else {
        None
    };

    let base_surface = friendly_surface_label(st.current_surface_name());
    let surface_name = menu.map_or(base_surface.clone(), |m| m.tr_surface(&base_surface));
    HudState {
        stage_name: sess.stage_name.clone(),
        surface_name,
        race_time_text: format_stage_time(sess.total_time_s()),
        penalty_text,
        progress_01: sess.progress_01(),
        distance_remaining_m: sess.distance_to_finish_m(),
        distance_driven_m,
        speed_kmh: st.speed_kmh,
        engine_rpm: st.engine_rpm,
        redline_rpm: rig.sim.config.engine.rpm_limit.max(6000.0),
        turbo_boost_01: st.turbo_spool.clamp(0.0, 1.0),
        engine_temp_c,
        gear_label: st.gear_label(),
        auto_shift: rig.auto_shift,
        throttle: rig.last_inputs.throttle,
        brake: rig.last_inputs.brake,
        handbrake: rig.last_inputs.handbrake,
        steer: rig.last_inputs.steer,
        ffb_output: st.ffb_output,
        off_track: sess.is_off_track(),
        call_for_help_penalty_s: sess.outside_assistance_penalty_s(),
        call_for_help_key_label: cfh_key_label,
        camera_label: rig.cam_mode.label().to_string(),
        input_label: rig.input_label.clone(),
        audio_label,
        dash_mode: rig.dash_mode,
        warnings,
        virtual_mirror_active,
        digidash_layout: Some(Arc::clone(&rig.digidash_layout)),
        minidash_layout: Some(Arc::clone(&rig.minidash_layout)),
        mechanical_alert,
        pacenote,
        banner,
        pause_menu,
        stage_results,
        replay_theater: None,
        pacenote_editor: None,
        fidelity_mode: match &sess.phase {
            StagePhase::Finished(res) => res.fidelity_mode,
            _ => sess.effective_fidelity_mode(),
        },
        practice_badge: HudPracticeBadge {
            practice_tainted: sess.practice_tainted,
            has_checkpoint: rig.practice_checkpoint.is_some(),
            rewinds_used: sess.practice_rewinds_used.min(u16::MAX as u32) as u16,
        },
        hud_config,
        telemetry_graph,
    }
}

#[cfg(test)]
fn build_replay_theater_overlay(rig: &ReplayRig) -> ReplayTheaterOverlay {
    build_replay_theater_overlay_localized(rig, None)
}

fn build_replay_theater_overlay_localized(
    rig: &ReplayRig,
    menu: Option<&LauncherMenu>,
) -> ReplayTheaterOverlay {
    let raw_dur = rig.player.duration_s();
    let dur = if raw_dur.is_finite() && raw_dur > 0.0 {
        raw_dur
    } else {
        0.0
    };
    let progress_01 = if dur > 1e-4 {
        (rig.player.time_s / dur).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let hud_cfg = menu.map_or_else(HudCustomization::default, |m| m.hud_config);
    let dash_mode = if rig.show_hud && !rig.clean_video && hud_cfg.show_dash {
        rig.dash_mode
    } else {
        HudDashMode::Off
    };
    let tv_zone_label = if rig.cam_mode == DriveCameraMode::TracksideTv {
        rig.last_tv_frame.map(|tv| {
            let src = if tv.authored_dls { "DLS" } else { "AUTO" };
            format!("TV {}/{} {src}", tv.zone_index + 1, tv.total_zones.max(1))
        })
    } else {
        None
    };
    let reset_markers = rig
        .timeline
        .reset_markers
        .iter()
        .map(|&(frac_01, kind)| ReplayResetMarker {
            frac_01,
            is_start_respawn: kind == ReplayResetKind::StartRespawn,
        })
        .collect();
    let cameras = DriveCameraMode::ALL
        .iter()
        .map(|m| ReplayCameraPill {
            label: m.label().to_string(),
        })
        .collect();

    ReplayTheaterOverlay {
        paused: rig.player.paused,
        scrubbing: rig.scrub_dragging,
        clean_video: rig.clean_video,
        show_restore_pill: rig.show_restore_pill,
        progress_01,
        time_text: format_stage_time(rig.player.time_s),
        duration_text: format_stage_time(dur),
        speed_scale: rig.player.speed_scale,
        dash_mode,
        hud_scale: hud_cfg.sanitized_scale(),
        split1_frac: rig.timeline.split1_frac,
        split2_frac: rig.timeline.split2_frac,
        reset_markers,
        cameras,
        active_camera: rig.cam_mode.index(),
        tv_zone_label,
        hovered: rig.theater_hovered,
        labels: menu.map_or_else(
            ReplayTheaterLabels::default,
            LauncherMenu::build_replay_theater_labels,
        ),
    }
}

#[cfg(test)]
fn build_replay_hud_state(rig: &ReplayRig, pose: &ReplayPose) -> HudState {
    build_replay_hud_state_localized(rig, pose, None)
}

fn build_replay_hud_state_localized(
    rig: &ReplayRig,
    pose: &ReplayPose,
    menu: Option<&LauncherMenu>,
) -> HudState {
    let f = &pose.frame;
    let gear_label = match f.gear_idx {
        0 => "R".to_string(),
        1 => "N".to_string(),
        g => (g - 1).to_string(),
    };
    let dur = rig.player.duration_s().max(0.01);
    let progress = (rig.player.time_s / dur).clamp(0.0, 1.0);
    let banner = if rig.player.paused && !rig.scrub_dragging {
        Some(HudBannerDisplay {
            title: menu.map_or_else(
                || "REPLAY PAUSED".to_string(),
                LauncherMenu::replay_paused_banner_title,
            ),
            subtitle: "[SPACE] RESUME   [LEFT/RIGHT] SCRUB   [TAB] MENU".to_string(),
            kind: HudBannerKind::Split,
        })
    } else {
        None
    };

    let total_len_m = rig.driveline.total_length_m();
    let (distance_driven_m, distance_remaining_m) = if let Some(proj) = rig.tv_driveline_proj
        && total_len_m > 1.0
    {
        let driven = proj.distance_m.clamp(0.0, total_len_m);
        (driven, (total_len_m - driven).max(0.0))
    } else {
        (
            rig.player.time_s * 20.0,
            (dur - rig.player.time_s).max(0.0) * 20.0,
        )
    };
    let raw_surf = rig.surface_db.material(f.surface_id).name;
    let surface_name = if raw_surf.trim().is_empty() {
        menu.map_or_else(|| "REPLAY".to_string(), |m| m.tr_ui("REPLAY", "REPLAY"))
    } else {
        let base = friendly_surface_label(&raw_surf);
        menu.map_or(base.clone(), |m| m.tr_surface(&base))
    };
    let audio_label = if rig.audio_muted {
        "MUTE".to_string()
    } else if rig
        .audio
        .as_ref()
        .is_some_and(|a| a.output_active && a.fmod_bank.is_some())
    {
        "FMOD".to_string()
    } else if rig.audio.as_ref().is_some_and(|a| a.output_active) {
        "LIVE".to_string()
    } else {
        "OFF".to_string()
    };

    let hud_config = menu.map_or_else(HudCustomization::default, |m| m.hud_config);
    HudState {
        stage_name: format!("REPLAY: {}", rig.stage_name),
        surface_name,
        race_time_text: format_stage_time(rig.player.time_s),
        penalty_text: Some(format!("{}X", format_replay_speed_scale(rig.player.speed_scale))),
        progress_01: progress,
        distance_remaining_m,
        distance_driven_m,
        speed_kmh: f.speed_kmh,
        engine_rpm: f.engine_rpm,
        redline_rpm: 7800.0,
        turbo_boost_01: (f.throttle * (f.engine_rpm / 6500.0)).clamp(0.0, 1.0),
        engine_temp_c: 90.0,
        gear_label,
        auto_shift: true,
        throttle: f.throttle,
        brake: f.brake,
        handbrake: f.handbrake,
        steer: f.steer,
        ffb_output: 0.0,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: rig.cam_mode.label().to_string(),
        input_label: "RPL".to_string(),
        audio_label,
        dash_mode: if rig.show_hud && !rig.clean_video {
            rig.dash_mode
        } else {
            HudDashMode::Off
        },
        warnings: HudWarnings {
            headlights: rig.headlights_on,
            handbrake: f.handbrake > 0.2,
            ..HudWarnings::default()
        },
        virtual_mirror_active: resolve_rearview_mirror_flags(
            rig.cam_mode,
            rig.virtual_mirror_enabled && !rig.clean_video && hud_config.show_virtual_mirror,
        )
        .1,
        digidash_layout: Some(Arc::clone(&rig.digidash_layout)),
        minidash_layout: Some(Arc::clone(&rig.minidash_layout)),
        mechanical_alert: None,
        pacenote: None,
        banner,
        pause_menu: None,
        stage_results: None,
        replay_theater: Some(build_replay_theater_overlay_localized(rig, menu)),
        pacenote_editor: None,
        fidelity_mode: FidelityMode::AuthenticNgp75,
        practice_badge: HudPracticeBadge::default(),
        hud_config,
        telemetry_graph: None,
    }
}

fn build_empty_replay_hud_state(rig: &ReplayRig) -> HudState {
    let audio_label = if rig.audio_muted {
        "MUTE".to_string()
    } else if rig.audio.as_ref().is_some_and(|a| a.output_active) {
        "LIVE".to_string()
    } else {
        "OFF".to_string()
    };
    HudState {
        stage_name: format!("REPLAY: {}", rig.stage_name),
        surface_name: "REPLAY".to_string(),
        race_time_text: format_stage_time(0.0),
        penalty_text: None,
        progress_01: 0.0,
        distance_remaining_m: rig.driveline.total_length_m(),
        distance_driven_m: 0.0,
        speed_kmh: 0.0,
        engine_rpm: 0.0,
        redline_rpm: 7800.0,
        turbo_boost_01: 0.0,
        engine_temp_c: 90.0,
        gear_label: "N".to_string(),
        auto_shift: true,
        throttle: 0.0,
        brake: 0.0,
        handbrake: 0.0,
        steer: 0.0,
        ffb_output: 0.0,
        off_track: false,
        call_for_help_penalty_s: 10.0,
        call_for_help_key_label: "F".to_string(),
        camera_label: rig.cam_mode.label().to_string(),
        input_label: "RPL".to_string(),
        audio_label,
        dash_mode: if rig.show_hud {
            HudDashMode::Digidash
        } else {
            HudDashMode::Off
        },
        warnings: HudWarnings {
            headlights: rig.headlights_on,
            ..HudWarnings::default()
        },
        virtual_mirror_active: resolve_rearview_mirror_flags(
            rig.cam_mode,
            rig.virtual_mirror_enabled,
        )
        .1,
        digidash_layout: Some(Arc::clone(&rig.digidash_layout)),
        minidash_layout: Some(Arc::clone(&rig.minidash_layout)),
        mechanical_alert: Some("EMPTY REPLAY RECORDING (0 FRAMES)".to_string()),
        pacenote: None,
        banner: Some(HudBannerDisplay {
            title: "EMPTY REPLAY".to_string(),
            subtitle: "RECORDING HAS NO FRAMES - PRESS [ESC] OR [TAB] FOR MENU".to_string(),
            kind: HudBannerKind::Warning,
        }),
        pause_menu: None,
        stage_results: None,
        replay_theater: None,
        pacenote_editor: None,
        fidelity_mode: FidelityMode::AuthenticNgp75,
        practice_badge: HudPracticeBadge::default(),
        hud_config: HudCustomization::default(),
        telemetry_graph: None,
    }
}

fn format_replay_speed_scale(speed_scale: f32) -> String {
    let clean = if speed_scale.is_finite() {
        speed_scale
    } else {
        1.0
    };
    if ((clean * 10.0) - (clean * 10.0).round()).abs() > 1e-3 {
        format!("{clean:.2}")
    } else {
        format!("{clean:.1}")
    }
}

fn format_replay_window_title<A>(rrig: &ReplayRig<A>, pose: Option<&ReplayPose>) -> String {
    if let Some(pose) = pose {
        let f = &pose.frame;
        let gear_label = match f.gear_idx {
            0 => "R".to_string(),
            1 => "N".to_string(),
            g => (g - 1).to_string(),
        };
        let state_tag = if rrig.player.paused { "PAUSED" } else { "PLAY" };
        format!(
            "RBR Native | REPLAY: {} | {}/{} ({}x {}) | {:3.0} km/h | G{} | {:4.0} RPM | [{}]",
            rrig.stage_name,
            format_stage_time(rrig.player.time_s),
            format_stage_time(rrig.player.duration_s()),
            format_replay_speed_scale(rrig.player.speed_scale),
            state_tag,
            f.speed_kmh,
            gear_label,
            f.engine_rpm,
            rrig.cam_mode.label(),
        )
    } else {
        format!(
            "RBR Native | REPLAY: {} | EMPTY REPLAY (0 FRAMES) | [{}]",
            rrig.stage_name,
            rrig.cam_mode.label(),
        )
    }
}

fn friendly_surface_label(raw: &str) -> String {
    let low = raw.to_ascii_lowercase();
    if low == "air" {
        "AIRBORNE".to_string()
    } else if low.contains("snowwall") || low.contains("snowbank") {
        "SNOWBANK".to_string()
    } else if low.contains("ice") {
        "ICE".to_string()
    } else if low.contains("snow") {
        "SNOW".to_string()
    } else if low.contains("tarmac") || low.contains("asphalt") || low.contains("concrete") {
        "TARMAC".to_string()
    } else if low.contains("gravel") || low.contains("dirt") || low.contains("mud") {
        "GRAVEL".to_string()
    } else if low.contains("grass") {
        "GRASS".to_string()
    } else if low.contains("water") {
        "WATER".to_string()
    } else {
        raw.split(['_', ' ']).next().unwrap_or(raw).to_ascii_uppercase()
    }
}

fn surface_to_effect_kind(st: SurfaceType, surface_name: &str) -> EffectSurfaceKind {
    let low = surface_name.to_ascii_lowercase();
    if low.contains("water") || low.contains("puddle") || low.contains("ford") {
        return EffectSurfaceKind::Water;
    }
    match st {
        SurfaceType::Tarmac => EffectSurfaceKind::Tarmac,
        SurfaceType::Gravel => EffectSurfaceKind::Gravel,
        SurfaceType::Dirt | SurfaceType::RoughOrUndefined => EffectSurfaceKind::Dirt,
        SurfaceType::Snow => EffectSurfaceKind::Snow,
        SurfaceType::Grass => EffectSurfaceKind::Grass,
    }
}

fn build_wheel_effect_inputs(
    sim: &VehicleSim,
    car_ini: Option<&CarIniData>,
    ground_offset_y: f32,
) -> [WheelEffectInput; 4] {
    let st = &sim.state;
    let body_mat = st.render_body_matrix();
    let vel_render = phys_to_render(st.linear_vel_phys);
    let shift = Vec3::Y * ground_offset_y;
    std::array::from_fn(|i| {
        let w = &st.wheels[i];
        let contact_pos = phys_to_render(w.contact_point_phys);
        let contact_normal = phys_to_render(w.contact_normal_phys).normalize_or(Vec3::Y);
        let spray_origin = car_ini
            .and_then(|c| c.dirtspray[i])
            .map_or(contact_pos + Vec3::Y * 0.16, |pt| {
                body_mat.transform_point3(Vec3::from(pt.pos) + shift)
            });
        WheelEffectInput {
            grounded: w.grounded,
            contact_pos,
            contact_normal,
            spray_origin,
            velocity: vel_render,
            slip_ratio: w.slip_ratio,
            slip_angle: w.slip_angle,
            normal_load: w.normal_load,
            tyre_width: sim.config.wheels[i]
                .tyre_override
                .tread_width
                .unwrap_or(0.22)
                .clamp(0.15, 0.30),
            surface: surface_to_effect_kind(w.surface_type, &w.surface_name),
            water_depth_m: st.water_depth_m,
        }
    })
}

fn sync_renderer_to_sim_localized(
    renderer: &mut Renderer,
    rig: &DrivingRig,
    pause_menu: Option<PauseMenuOverlay>,
    stage_results: Option<PostStageResultsOverlay>,
    school_prompt: Option<String>,
    bindings: &ControlBindings,
    menu: Option<&LauncherMenu>,
) {
    let st = &rig.sim.state;
    let body = st.render_body_matrix();
    let steer = std::array::from_fn(|i| st.wheels[i].steer_angle);
    let spin = std::array::from_fn(|i| st.wheels[i].spin_angle);
    let jounce = std::array::from_fn(|i| st.wheels[i].visual_jounce_z);
    renderer.set_vehicle_pose(body, steer, spin, jounce);
    renderer.set_steering_wheel_angle(st.steer_wheel_angle_rad);
    renderer.set_wiper_angle(st.wiper_angle_rad);
    renderer.set_vehicle_lights(VehicleLightState {
        brake: st.brake_lights_on,
        reverse: st.reverse_lights_on,
        headlights: st.headlights_on,
    });
    renderer.set_headlight_damage(st.damage.headlight_damage[0], st.damage.headlight_damage[1]);
    renderer.set_night_dusk(rig.night_dusk);

    // Split active 6-DOF tumbling bodies into detached car panels (slots 12..=18) vs breakable props.
    let mut detached_panels = std::array::from_fn(|pi| DetachedPanelPose {
        detached: st.damage.panel_detached[pi],
        world_matrix: None,
    });
    let mut prop_items = Vec::new();
    for dp in &rig.sim.dynamic_props {
        match dp.kind {
            DynamicPropKind::DetachedCarPanel(panel) => {
                detached_panels[panel.index()].detached = true;
                detached_panels[panel.index()].world_matrix = Some(dp.render_model_matrix());
            }
            DynamicPropKind::FencePost | DynamicPropKind::BreakableProp => {
                prop_items.push(DynamicPropRenderItem {
                    model_matrix: dp.render_model_matrix(),
                    // Swap Y/Z half-extents to match LH Y-up render axes.
                    half_extents: Vec3::new(dp.half_extents.x, dp.half_extents.z, dp.half_extents.y),
                    color_rgb: dp.color_rgb,
                });
            }
        }
    }
    renderer.set_detached_panels(detached_panels);
    renderer.set_knocked_props(rig.sim.knocked_props());
    renderer.update_dynamic_props(&prop_items);
    renderer.update_car_deformation(&st.damage.deform_zones, st.damage.deform_revision);

    // Sync interior crew visibility, LM_Driver.ini animation, rearview mirror RTT, and 3D START_CLOCK.
    renderer.set_hide_driver_in_cockpit(rig.cam_mode == DriveCameraMode::Cockpit);
    let hud_show_mirror = menu.is_none_or(|m| m.hud_config.show_virtual_mirror);
    let (mirror_rtt, mirror_virtual) =
        resolve_rearview_mirror_flags(rig.cam_mode, rig.virtual_mirror_enabled && hud_show_mirror);
    renderer.set_rearview_mirror(mirror_rtt, mirror_virtual);
    let clock_state = match rig.session.phase {
        StagePhase::Countdown { remaining_s } => {
            StartClockDisplayState::from_seconds(remaining_s, false)
        }
        StagePhase::Running | StagePhase::Finished(_) => {
            StartClockDisplayState::from_seconds(rig.session.race_time_s, true)
        }
    };
    renderer.set_start_clock_state(clock_state);
    renderer.set_driver_anim_input(DriverAnimInput {
        steer_wheel_angle_rad: st.steer_wheel_angle_rad,
        gear_shift_timer_s: rig.gear_shift_timer_s,
        handbrake_01: rig.last_inputs.handbrake,
    });
    renderer.update_animated_characters(st.sim_time_s as f32);

    // Update ghost car pose synchronized to stage race clock.
    if let Some(ghost) = &rig.ghost
        && matches!(rig.session.phase, StagePhase::Running | StagePhase::Finished(_))
        && let Some(gp) = ghost.sample_at(rig.session.race_time_s)
    {
        renderer.set_ghost_pose(
            true,
            gp.body_render_mat,
            gp.frame.wheel_steer,
            gp.frame.wheel_spin,
            gp.frame.wheel_jounce,
        );
    } else {
        renderer.set_ghost_pose(false, glam::Mat4::ZERO, [0.0; 4], [0.0; 4], [0.0; 4]);
    }

    renderer.set_hud(Some(build_hud_state_localized(
        rig,
        pause_menu,
        stage_results,
        school_prompt,
        bindings,
        menu,
    )));
}

#[cfg(test)]
fn sync_renderer_to_replay_pose(
    renderer: &mut Renderer,
    rrig: &ReplayRig,
    pose: &ReplayPose,
    car_vel_render: Vec3,
    dt_precip: f32,
) {
    sync_renderer_to_replay_pose_localized(renderer, rrig, pose, car_vel_render, dt_precip, None);
}

fn sync_renderer_to_replay_pose_localized(
    renderer: &mut Renderer,
    rrig: &ReplayRig,
    pose: &ReplayPose,
    car_vel_render: Vec3,
    dt_precip: f32,
    menu: Option<&LauncherMenu>,
) {
    renderer.set_vehicle_pose(
        pose.body_render_mat,
        pose.frame.wheel_steer,
        pose.frame.wheel_spin,
        pose.frame.wheel_jounce,
    );
    let steer_wheel_rad = (pose.frame.wheel_steer[0] * 8.5).clamp(-4.71, 4.71);
    renderer.set_steering_wheel_angle(steer_wheel_rad);
    renderer.set_driver_anim_input(DriverAnimInput {
        steer_wheel_angle_rad: steer_wheel_rad,
        gear_shift_timer_s: rrig.gear_shift_timer_s,
        handbrake_01: pose.frame.handbrake,
    });
    renderer.set_vehicle_lights(VehicleLightState {
        brake: pose.frame.brake > 0.05,
        reverse: pose.frame.gear_idx == 0,
        headlights: rrig.headlights_on,
    });
    let wipers_active =
        rrig.weather_preset.kind.is_rain() || rrig.weather_preset.kind.is_snow();
    let wiper_angle_rad = if wipers_active {
        let phase = (rrig.player.time_s.max(0.0) * 0.95 * std::f32::consts::TAU)
            .rem_euclid(std::f32::consts::TAU);
        0.5 * (1.0 - phase.cos()) * 1.10
    } else {
        0.0
    };
    renderer.set_wiper_angle(wiper_angle_rad);
    renderer.set_night_dusk(rrig.night_dusk);
    renderer.update_precipitation(dt_precip, car_vel_render);
    renderer.update_windscreen(
        dt_precip,
        WindscreenOverlayInput {
            visible: rrig.cam_mode.has_windscreen(),
            precip_intensity: rrig.weather_preset.precipitation_intensity,
            is_snow: rrig.weather_preset.kind.is_snow(),
            speed_mps: car_vel_render.length(),
            water_depth_m: 0.0,
            wiper_angle_rad,
            wipers_active,
            crack_damage: 0.0,
        },
    );
    renderer.set_hide_driver_in_cockpit(rrig.cam_mode == DriveCameraMode::Cockpit);
    let hud_show_mirror = menu.is_none_or(|m| m.hud_config.show_virtual_mirror);
    let (mirror_rtt, mirror_virtual) = resolve_rearview_mirror_flags(
        rrig.cam_mode,
        rrig.virtual_mirror_enabled && !rrig.clean_video && hud_show_mirror,
    );
    renderer.set_rearview_mirror(mirror_rtt, mirror_virtual);
    renderer.set_start_clock_state(StartClockDisplayState::from_seconds(
        rrig.player.time_s,
        true,
    ));
    renderer.update_animated_characters(rrig.player.time_s);
    renderer.set_ghost_pose(false, glam::Mat4::ZERO, [0.0; 4], [0.0; 4], [0.0; 4]);
    // Always submit replay `HudState` so `!rrig.show_hud` activates `HudDashMode::Off` while
    // keeping critical banners (e.g. `"REPLAY PAUSED"`) visible.
    renderer.set_hud(Some(build_replay_hud_state_localized(rrig, pose, menu)));
}

/// Builds a world-space car-mounted `Camera` from a `<car>.ini` `[Cam_*]` definition, honoring
/// car chassis roll (`body_mat` + valid non-degenerate `CarCameraDef::up`, while staying immune to
/// Z-up exporter `Up = (0, 0.05, 0.998)` artifacts ignored by `RBR!0x004663f0`) and `<car>.ini`
/// `Near` clip distance.
///
/// Provenance: rbr_sse_non4gb:0x00469210, rbr_sse_non4gb:0x004663f0
fn transform_car_cam_def(
    def: &CarCameraDef,
    body_mat: Mat4,
    ground_offset_y: f32,
    aspect: f32,
) -> (Vec3, Vec3, Camera) {
    let shift = Vec3::Y * ground_offset_y;
    let local_eye = Vec3::from(def.pos) + shift;
    let local_target = Vec3::from(def.target) + shift;
    let local_fwd = (local_target - local_eye).normalize_or(Vec3::NEG_Z);
    let raw_up = Vec3::from(def.up);
    let local_up = if raw_up.is_finite() && raw_up.length_squared() > 1e-6 {
        let u = raw_up.normalize();
        // Shipped `<car>.ini` files from Z-up 3ds Max exporters frequently author `Up = (0, 0, 1)`
        // or `(0, 0.05, 0.998)` nearly collinear with `.sgc` forward `-Z`; retail `RBR!0x004663f0`
        // ignores `Up` and aligns the camera to car-body roof up (`Vec3::Y`). Honor valid Y-up
        // tilted `def.up` vectors while falling back to car-body `Vec3::Y` for Z-up artifacts.
        if u.y > 0.5 && u.dot(local_fwd).abs() < 0.85 {
            u
        } else {
            Vec3::Y
        }
    } else {
        Vec3::Y
    };
    let eye = body_mat.transform_point3(local_eye);
    let target = body_mat.transform_point3(local_target);
    let world_up = body_mat.transform_vector3(local_up).normalize_or(Vec3::Y);
    let cam = Camera::look_at_with_up(eye, target, world_up, def.widescreen_fov_x_deg(aspect))
        .with_near_plane(def.near);
    (eye, target, cam)
}

#[allow(clippy::too_many_arguments)]
fn compute_chase_camera_from_pose(
    body_mat: Mat4,
    cog: Vec3,
    fwd: Vec3,
    car_ini: Option<&CarIniData>,
    ground_offset_y: f32,
    aspect: f32,
    mode: DriveCameraMode,
    prev_eye: &mut Vec3,
    prev_target: &mut Vec3,
    dt: f32,
) -> Camera {
    let fwd_flat = Vec3::new(fwd.x, 0.0, fwd.z).normalize_or(Vec3::Z);
    let right = Vec3::Y.cross(fwd_flat).normalize_or(Vec3::X);

    match mode {
        DriveCameraMode::Chase => {
            // Use authentic `<car>.ini` `[Cam_external]` geometry & Hor+ FOV scaled cleanly so the
            // full car body, rear tyres, ground shadow, skidmarks, and dust plumes stay in frame.
            let (desired_eye, desired_target, fov_x) = if let Some(ext) = car_ini.and_then(|c| c.external) {
                let back_dist = (ext.pos[2] + 3.5).clamp(5.6, 8.2);
                let up_h = ((ext.pos[1] + ground_offset_y) * 0.82).clamp(1.85, 2.55);
                let tgt_fwd = (-ext.target[2] + 3.2).clamp(4.0, 7.5);
                let tgt_h = (ext.target[1] + ground_offset_y * 0.6).clamp(0.70, 1.15);
                (
                    cog - fwd_flat * back_dist + Vec3::Y * up_h,
                    cog + fwd_flat * tgt_fwd + Vec3::Y * tgt_h,
                    ext.widescreen_fov_x_deg(aspect).clamp(62.0, 78.0),
                )
            } else {
                (
                    cog - fwd_flat * 6.4 + Vec3::Y * 2.15,
                    cog + fwd_flat * 4.8 + Vec3::Y * 0.85,
                    68.0,
                )
            };
            let snap = !prev_eye.is_finite()
                || !prev_target.is_finite()
                || prev_eye.distance_squared(desired_eye) > 25.0 * 25.0
                || dt <= 1e-6;
            if snap {
                *prev_eye = desired_eye;
                *prev_target = desired_target;
            } else {
                let alpha = 1.0 - (-8.0 * dt).exp();
                *prev_eye = prev_eye.lerp(desired_eye, alpha);
                *prev_target = prev_target.lerp(desired_target, alpha);
            }
            Camera::look_at(*prev_eye, *prev_target, fov_x)
        }
        DriveCameraMode::Bonnet => {
            if let Some(def) = car_ini.and_then(|c| c.bonnet2.or(c.bonnet)) {
                let (eye, target, cam) = transform_car_cam_def(&def, body_mat, ground_offset_y, aspect);
                *prev_eye = eye;
                *prev_target = target;
                cam
            } else {
                let car_up = body_mat.transform_vector3(Vec3::Y).normalize_or(Vec3::Y);
                let eye = cog + fwd * 0.45 + car_up * 0.92;
                let target = eye + fwd * 25.0 - car_up * 0.5;
                *prev_eye = eye;
                *prev_target = target;
                Camera::look_at_with_up(eye, target, car_up, 72.0).with_near_plane(0.11)
            }
        }
        DriveCameraMode::Bumper => {
            if let Some(def) = car_ini.and_then(|c| c.bonnet.or(c.bonnet2)) {
                let (eye, target, cam) = transform_car_cam_def(&def, body_mat, ground_offset_y, aspect);
                *prev_eye = eye;
                *prev_target = target;
                cam
            } else {
                let car_up = body_mat.transform_vector3(Vec3::Y).normalize_or(Vec3::Y);
                let eye = cog + fwd * 1.45 + car_up * 0.55;
                let target = eye + fwd * 25.0 - car_up * 0.3;
                *prev_eye = eye;
                *prev_target = target;
                Camera::look_at_with_up(eye, target, car_up, 74.0).with_near_plane(0.08)
            }
        }
        DriveCameraMode::Cockpit => {
            if let Some(def) = car_ini.and_then(|c| c.internal) {
                let (eye, target, cam) = transform_car_cam_def(&def, body_mat, ground_offset_y, aspect);
                *prev_eye = eye;
                *prev_target = target;
                cam
            } else {
                let car_up = body_mat.transform_vector3(Vec3::Y).normalize_or(Vec3::Y);
                let car_right = car_up.cross(fwd).normalize_or(right);
                let eye = cog - car_right * 0.32 - fwd * 0.25 + car_up * 0.85;
                let target = eye + fwd * 20.0 - car_up * 0.6;
                *prev_eye = eye;
                *prev_target = target;
                Camera::look_at_with_up(eye, target, car_up, 72.0).with_near_plane(0.11)
            }
        }
        DriveCameraMode::Backseat => {
            if let Some(def) = car_ini.and_then(|c| c.backseat.or(c.internal)) {
                let (eye, target, cam) = transform_car_cam_def(&def, body_mat, ground_offset_y, aspect);
                *prev_eye = eye;
                *prev_target = target;
                cam
            } else {
                let car_up = body_mat.transform_vector3(Vec3::Y).normalize_or(Vec3::Y);
                let eye = cog - fwd * 0.40 + car_up * 0.88;
                let target = eye + fwd * 20.0 - car_up * 0.5;
                *prev_eye = eye;
                *prev_target = target;
                Camera::look_at_with_up(eye, target, car_up, 74.0).with_near_plane(0.11)
            }
        }
        DriveCameraMode::TracksideHero => {
            let desired_eye = cog + fwd_flat * 5.2 - right * 3.4 + Vec3::Y * 1.45;
            let desired_target = cog + Vec3::Y * 0.35;
            let snap = !prev_eye.is_finite()
                || !prev_target.is_finite()
                || prev_eye.distance_squared(desired_eye) > 25.0 * 25.0
                || dt <= 1e-6;
            if snap {
                *prev_eye = desired_eye;
                *prev_target = desired_target;
            } else {
                let alpha = 1.0 - (-12.0 * dt).exp();
                *prev_eye = prev_eye.lerp(desired_eye, alpha);
                *prev_target = prev_target.lerp(desired_target, alpha);
            }
            Camera::look_at(*prev_eye, *prev_target, 54.0)
        }
        DriveCameraMode::TracksideTv | DriveCameraMode::FreeFly => {
            Camera::look_at(*prev_eye, *prev_target, 62.0)
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn compute_chase_camera(
    sim: &VehicleSim,
    car_ini: Option<&CarIniData>,
    ground_offset_y: f32,
    aspect: f32,
    mode: DriveCameraMode,
    prev_eye: &mut Vec3,
    prev_target: &mut Vec3,
    dt: f32,
) -> Camera {
    compute_chase_camera_from_pose(
        sim.state.render_body_matrix(),
        sim.state.render_cog_pos(),
        sim.state.render_forward(),
        car_ini,
        ground_offset_y,
        aspect,
        mode,
        prev_eye,
        prev_target,
        dt,
    )
}

/// Simple pure-pursuit driveline follower used by `--drive-test`.
fn driveline_autopilot(rig: &DrivingRig) -> CarInputs {
    if rig.driveline_phys.len() < 4 {
        return CarInputs {
            throttle: 0.95,
            auto_shift: true,
            ..CarInputs::default()
        };
    }

    let pos = rig.sim.state.cog_pos_phys;
    let rot = rig.sim.state.orientation_phys;
    let fwd = rot * Vec3::NEG_Y;
    let left = rot * Vec3::X;

    let mut best_i = 0usize;
    let mut best_d = f32::INFINITY;
    for (i, &p) in rig.driveline_phys.iter().enumerate() {
        let d = (p - pos).length_squared();
        if d < best_d {
            best_d = d;
            best_i = i;
        }
    }

    let lookahead_m = (9.0 + rig.sim.state.speed_kmh * 0.12).clamp(9.0, 18.0);
    let mut target_i = best_i;
    let mut accum = 0.0f32;
    while target_i + 1 < rig.driveline_phys.len() && accum < lookahead_m {
        accum += (rig.driveline_phys[target_i + 1] - rig.driveline_phys[target_i]).length();
        target_i += 1;
    }

    let to_target = rig.driveline_phys[target_i] - pos;
    let local_fwd = to_target.dot(fwd);
    let local_left = to_target.dot(left);
    let heading_err = local_left.atan2(local_fwd.max(2.0));
    let steer = (heading_err * 2.4).clamp(-1.0, 1.0);

    let throttle = if heading_err.abs() > 0.25 && rig.sim.state.speed_kmh > 32.0 {
        0.35
    } else if heading_err.abs() > 0.12 {
        0.72
    } else {
        1.0
    };
    let brake = if heading_err.abs() > 0.40 && rig.sim.state.speed_kmh > 45.0 {
        0.45
    } else {
        0.0
    };

    CarInputs {
        throttle,
        brake,
        steer,
        handbrake: 0.0,
        clutch: 0.0,
        auto_shift: true,
        ..CarInputs::default()
    }
}

/// Maps a loaded [`TrackWeatherPreset`] into live physics `(road_wetness, ambient_temp_offset_k)`
/// feeding tyre wetness friction (`RBR!0x00531c70`, `NGP.dll!0x10089ee0`) and engine cooling.
fn weather_physics_conditions(preset: &TrackWeatherPreset) -> (f32, f32) {
    let (min_wet, temp_off_k) = match preset.kind {
        WeatherPresetKind::Clear => (0.0, 0.0),
        WeatherPresetKind::PartlyCloudy => (0.0, -1.0),
        WeatherPresetKind::Overcast => (0.10, -2.0),
        WeatherPresetKind::LightFog => (0.22, -3.0),
        WeatherPresetKind::HeavyFog => (0.35, -3.5),
        WeatherPresetKind::LightRain => (0.48, -4.0),
        WeatherPresetKind::HeavyRain => (0.90, -5.0),
        WeatherPresetKind::LightSnow => (0.65, -14.0),
        WeatherPresetKind::HeavySnow => (0.85, -18.0),
    };
    (preset.wetness.max(min_wet).clamp(0.0, 1.0), temp_off_k)
}

fn condition_wetness_factor(condition: &str) -> f32 {
    let low = condition.to_ascii_lowercase();
    if low.contains("wet") {
        0.95
    } else if low.contains("damp") {
        0.45
    } else {
        0.0
    }
}

fn weather_preset_wants_headlights(kind: WeatherPresetKind) -> bool {
    matches!(
        kind,
        WeatherPresetKind::HeavyRain
            | WeatherPresetKind::HeavyFog
            | WeatherPresetKind::HeavySnow
    )
}

fn update_weather_auto_headlights(
    prev_kind: WeatherPresetKind,
    next_kind: WeatherPresetKind,
    night_dusk: f32,
    headlights_on: bool,
    headlights_auto_night: bool,
    headlights_auto_weather: bool,
) -> (bool, bool, bool) {
    let prev_storm = weather_preset_wants_headlights(prev_kind);
    let next_storm = weather_preset_wants_headlights(next_kind);
    if !prev_storm && next_storm {
        if headlights_on {
            (true, headlights_auto_night, headlights_auto_weather)
        } else {
            (true, false, true)
        }
    } else if prev_storm && !next_storm {
        if headlights_auto_weather {
            if night_dusk >= 0.45 {
                (true, true, false)
            } else {
                (false, false, false)
            }
        } else {
            (headlights_on, headlights_auto_night, false)
        }
    } else {
        (headlights_on, headlights_auto_night, headlights_auto_weather)
    }
}

fn next_weather_preset_kind(kind: WeatherPresetKind) -> WeatherPresetKind {
    match kind {
        WeatherPresetKind::Clear => WeatherPresetKind::PartlyCloudy,
        WeatherPresetKind::PartlyCloudy => WeatherPresetKind::Overcast,
        WeatherPresetKind::Overcast => WeatherPresetKind::LightFog,
        WeatherPresetKind::LightFog => WeatherPresetKind::HeavyFog,
        WeatherPresetKind::HeavyFog => WeatherPresetKind::LightRain,
        WeatherPresetKind::LightRain => WeatherPresetKind::HeavyRain,
        WeatherPresetKind::HeavyRain => WeatherPresetKind::LightSnow,
        WeatherPresetKind::LightSnow => WeatherPresetKind::HeavySnow,
        WeatherPresetKind::HeavySnow => WeatherPresetKind::Clear,
    }
}

fn resolve_stage_weather_preset(
    game_root: &Path,
    stage_stem: &str,
    cli_weather: Option<WeatherPresetKind>,
    condition: &str,
    is_snow_stage: bool,
) -> TrackWeatherPreset {
    let cond_wet = condition_wetness_factor(condition);
    let kind = cli_weather.unwrap_or(if cond_wet >= 0.8 {
        if is_snow_stage {
            WeatherPresetKind::HeavySnow
        } else {
            WeatherPresetKind::HeavyRain
        }
    } else if cond_wet >= 0.3 {
        WeatherPresetKind::Overcast
    } else {
        WeatherPresetKind::Clear
    });
    load_track_weather_preset(game_root, stage_stem, kind, cond_wet)
}

fn build_scene_and_rig(
    cli: &CliArgs,
    pacenote_opts: Option<(&str, &str, f32)>,
) -> Result<(SceneData, Option<DrivingRig>), Box<dyn std::error::Error>> {
    build_scene_and_rig_with_caches(cli, pacenote_opts, global_asset_cache(), None)
}

fn build_scene_and_rig_with_caches(
    cli: &CliArgs,
    pacenote_opts: Option<(&str, &str, f32)>,
    asset_cache: &AssetCache,
    vfs_cache: Option<&WarmVfsCache>,
) -> Result<(SceneData, Option<DrivingRig>), Box<dyn std::error::Error>> {
    let (scene, prep_rig) = build_scene_and_rig_prepared(
        cli,
        pacenote_opts,
        asset_cache,
        vfs_cache,
        &mut |_, _| {},
        None,
    )
    .map_err(|e| -> Box<dyn std::error::Error> { e.to_string().into() })?;
    let rig = prep_rig.map(|r| r.map_audio(|spec| spec.map(DeferredStageAudioSpec::instantiate)));
    Ok((scene, rig))
}

fn build_scene_and_rig_prepared(
    cli: &CliArgs,
    pacenote_opts: Option<(&str, &str, f32)>,
    asset_cache: &AssetCache,
    vfs_cache: Option<&WarmVfsCache>,
    progress: &mut dyn FnMut(f32, &str),
    cancel: Option<&AtomicBool>,
) -> Result<(SceneData, Option<PreparedDrivingRig>), AsyncLoadError> {
    let is_cancelled = || cancel.is_some_and(|c| c.load(Ordering::Relaxed));
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }
    let t0 = Instant::now();
    let mut scene = if let Some(stem) = &cli.stage {
        let mut opts = StageLoadOptions::new(stem);
        opts.condition.clone_from(&cli.condition);
        load_stage_with_cache(
            &cli.game_root,
            &opts,
            &mut |p, msg| progress(p * 0.45, msg),
            cancel,
            asset_cache,
        )?
    } else {
        empty_scene_for_root(&cli.game_root)
    };
    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }

    let normalized_car = cli
        .car
        .as_deref()
        .map(|c| normalize_car_spec(&cli.game_root, c));
    let wants_drive = (cli.drive || (cli.screenshot.is_none() && !cli.free_cam))
        && cli.stage.is_some()
        && normalized_car.is_some();

    let mut rig = None;
    let mut chosen_tyre = cli.tyre.unwrap_or(TyreKind::Tarmac);
    let mut ghost_car_spec: Option<(String, TyreKind)> = None;
    if wants_drive
        && let (Some(stem), Some(car_sgc)) = (&cli.stage, &normalized_car)
    {
        let (mut built_rig, auto_tyre, gcar) = build_driving_rig_prepared(
            cli,
            stem,
            car_sgc,
            scene.start_pose.position,
            scene.start_pose.forward,
            pacenote_opts,
            vfs_cache,
            progress,
            cancel,
        )?;
        let is_snow = auto_tyre == TyreKind::Snow;
        let weather_preset = resolve_stage_weather_preset(
            &cli.game_root,
            stem,
            cli.weather,
            &cli.condition,
            is_snow,
        );
        scene.atmosphere = Atmosphere::from_weather_preset(&weather_preset);
        scene.atmosphere.night_dusk_factor = cli.night_dusk;
        let weather_wants_lights = cli.condition.eq_ignore_ascii_case("wet")
            || weather_preset_wants_headlights(weather_preset.kind);
        if cli.night_dusk >= 0.45 || weather_wants_lights {
            built_rig.sim.set_headlights(true);
            built_rig.headlights_auto_night = cli.night_dusk >= 0.45 && !weather_wants_lights;
            built_rig.headlights_auto_weather = weather_wants_lights;
        }
        if weather_preset.kind.is_rain() || weather_preset.kind.is_snow() {
            built_rig.sim.set_wipers(true);
        }
        if let Some(audio) = built_rig.audio.as_mut() {
            audio.rain_lvl = if weather_preset.kind.is_rain() {
                weather_preset.precipitation_intensity
            } else {
                0.0
            };
            audio.wind_lvl = 0.25 + 0.50 * weather_preset.precipitation_intensity;
            audio.crowd_lvl = 0.55;
        }
        let (road_wet, temp_off_k) = weather_physics_conditions(&weather_preset);
        built_rig.sim.set_weather_conditions(road_wet, temp_off_k);
        built_rig
            .stage_collision
            .set_wet_weather_active(resolve_drive_wet_water(cli, &weather_preset));
        built_rig.weather_preset = weather_preset;
        chosen_tyre = auto_tyre;
        ghost_car_spec = gcar;
        rig = Some(built_rig);
    } else if let Some(stem) = &cli.stage {
        let is_snow = cli.tyre == Some(TyreKind::Snow);
        let weather_preset = resolve_stage_weather_preset(
            &cli.game_root,
            stem,
            cli.weather,
            &cli.condition,
            is_snow,
        );
        scene.atmosphere = Atmosphere::from_weather_preset(&weather_preset);
        scene.atmosphere.night_dusk_factor = cli.night_dusk;
    }

    if let Some(car_path) = &normalized_car {
        let mut opts = CarLoadOptions::new(car_path);
        opts.tyre = chosen_tyre;
        opts.dynamic_car = rig.is_some();
        load_car_into_scene_with_cache(
            &cli.game_root,
            &opts,
            &mut scene,
            &mut |p, msg| progress(0.66 + p * 0.20, msg),
            cancel,
            asset_cache,
        )?;
    }

    if let Some((gcar, gtyre)) = ghost_car_spec {
        if is_cancelled() {
            return Err(AsyncLoadError::Cancelled);
        }
        progress(0.87, "LOADING GHOST VEHICLE");
        let mut gopts = CarLoadOptions::new(gcar);
        gopts.tyre = gtyre;
        gopts.as_ghost = true;
        if let Err(err) = load_car_into_scene_with_cache(
            &cli.game_root,
            &gopts,
            &mut scene,
            &mut |_, _| {},
            cancel,
            asset_cache,
        ) {
            if matches!(err, RenderError::Cancelled) {
                return Err(AsyncLoadError::Cancelled);
            }
            eprintln!("Warning: could not load ghost car mesh ({err})");
        }
    }

    if is_cancelled() {
        return Err(AsyncLoadError::Cancelled);
    }
    // Spawn authentic `.sgs`/`.sga` start-line countdown marshal & trackside spectators snapped to terrain
    // (skipped in car-only preview where no stage is loaded).
    let marshals = if cli.stage.is_some() {
        progress(0.90, "SPAWNING START MARSHALS & CREW");
        spawn_stage_start_marshals_with_cache(
            &cli.game_root,
            &mut scene,
            |x, z, fallback_y| {
                if let Some(ref r) = rig
                    && let Some(hit) = r.stage_collision.ground_below(x, z, fallback_y + 4.0)
                {
                    hit.position.z
                } else {
                    fallback_y
                }
            },
            asset_cache,
        )
    } else {
        0
    };

    eprintln!(
        "Loaded scene in {:.2}s: {} verts, {} tris, {} draws, {} GPU textures (stage {}/{}, car {}/{}, deform_meshes {}, animated_chars {})",
        t0.elapsed().as_secs_f32(),
        scene.vertices.len(),
        scene.indices.len() / 3,
        scene.draws.len(),
        scene.textures.len(),
        scene.stage_textures_resolved,
        scene.stage_textures_total,
        scene.car_textures_resolved,
        scene.car_textures_total,
        scene.deformable_car_meshes.len(),
        marshals,
    );
    Ok((scene, rig))
}

/// Returns the elapsed simulation interval `dt` for `--drive-test` 60 Hz session/recorder/audio
/// ticks at the end of each 5-step (300 Hz -> 60 Hz) block (plus any trailing partial block on the
/// final step), eliminating the step-0 13.3 ms phase lead.
fn drive_test_session_step_dt(step: usize, total_steps: usize) -> Option<f32> {
    if step % 5 == 4 {
        Some(FIXED_DT * 5.0)
    } else if step + 1 == total_steps {
        Some(FIXED_DT * ((step % 5) + 1) as f32)
    } else {
        None
    }
}

fn finalize_drive_test_rpl(
    cli: &CliArgs,
    rig: &DrivingRig,
    rpl_recorder: RplInputRecorder,
) -> RplReplayFile {
    let setup_lsp = cli
        .setup_path
        .as_ref()
        .and_then(|p| fs::read_to_string(p).ok());
    let stage_id = resolve_stage_id_from_spec(&rig.stage_spec);
    let car_slot = resolve_car_slot_from_cars_ini(&cli.game_root, &rig.car_sgc).unwrap_or(0) as u32;
    let wetness_mode = if cli.condition.eq_ignore_ascii_case("wet") {
        2
    } else if cli.condition.eq_ignore_ascii_case("damp") {
        1
    } else {
        0
    };
    let mut rpl = rpl_recorder.finish(
        &rig.session.stage_name,
        stage_id,
        car_slot,
        0,
        0,
        300,
        setup_lsp,
    );
    rpl.set_wetness_mode(wetness_mode);
    if rig.stage_collision.wet_weather_active() != (wetness_mode == 2) {
        rpl.set_wet_water_override(rig.stage_collision.wet_weather_active());
    }
    rpl.damage_snapshot = Some(rig.sim.stage_start_damage().to_rpl_damage_snapshot());
    let finish_s = match &rig.session.phase {
        StagePhase::Finished(res) => res.raw_time_s,
        _ => rig.session.race_time_s,
    };
    rpl.replay_info[0] = rig.session.split1_s.unwrap_or(0.0);
    rpl.replay_info[1] = rig.session.split2_s.unwrap_or(0.0);
    rpl.replay_info[2] = finish_s;
    rpl
}

fn save_explicit_interactive_replay(explicit: &Path, rec: &ReplayRecording) -> Result<(), String> {
    if explicit
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("rpl"))
    {
        return Err(format!(
            "refusing to write .rbrrpl pose recording into deterministic .rpl path '{}'",
            explicit.display()
        ));
    }
    rec.save_to_file(explicit)
        .map_err(|e| format!("failed to save replay '{}': {e}", explicit.display()))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = match parse_args() {
        Ok(c) => c,
        Err(msg) => {
            eprintln!("{msg}");
            std::process::exit(2);
        }
    };

    if cli.list_inputs {
        let mgr = InputManager::new(true);
        mgr.print_connected_devices();
        return Ok(());
    }

    // Standalone Replay Playback mode (`--replay <file>`)
    if let Some(rpl_path) = cli.replay_path.clone() {
        let is_rpl = rpl_path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("rpl"));
        if is_rpl && cli.verify_determinism && cli.screenshot.is_none() && !cli.open_menu {
            let rpl = load_rpl_file_or_rbz(&cli.game_root, &rpl_path)?;
            let label = rpl_path.display().to_string();
            let _rec = resimulate_rpl_to_recording(&cli, &rpl, &label)?;
            return Ok(());
        }

        if cli.screenshot.is_none() && !cli.open_menu {
            let mut menu = LauncherMenu::new(
                &cli.game_root,
                cli.saves_dir.clone(),
                cli.stage.as_deref(),
                cli.car.as_deref(),
                &cli.condition,
                !cli.no_countdown,
                false,
            );
            if let Some(tab) = cli.menu_tab {
                menu.active_tab = tab;
            }
            let initial_scene = empty_scene_for_root(&cli.game_root);
            let initial_cam = Camera::from_preset(cli.camera, initial_scene.start_pose);
            return run_window_app(
                cli,
                initial_scene,
                None,
                None,
                menu,
                initial_cam,
                Some(InitialAsyncRequest::ReplayPath(rpl_path)),
            );
        }

        let (scene, mut rrig) = build_replay_scene_and_rig(&cli, &rpl_path)?;
        if let Some(out_path) = &cli.screenshot {
            let mut renderer = Renderer::new_headless_with_config(
                &scene,
                RendererConfig {
                    msaa_samples: cli.msaa_samples,
                    bloom_enabled: cli.bloom_enabled,
                    ..RendererConfig::default()
                },
            )?;
            let dur = rrig.player.duration_s().max(0.0);
            let mid_t = (dur * 0.25).clamp(1.0_f32.min(dur), dur);
            rrig.player.time_s = mid_t;
            let cam = if let Some(pose) = rrig.player.sample_at(mid_t) {
                let car_pos_phys = Vec3::from(pose.frame.car_origin_phys);
                let mut cursor = ReplayDrivelineCursor::default();
                let (proj, _) = rrig.driveline.advance_replay_cursor(
                    &rrig.player.recording.frames,
                    mid_t,
                    car_pos_phys,
                    pose.frame.flags,
                    &mut cursor,
                    true,
                );
                rrig.tv_driveline_proj = Some(proj);
                let mut eye = Vec3::NAN;
                let mut target = Vec3::NAN;
                let aspect = cli.width as f32 / cli.height.max(1) as f32;
                let cam_out = if cli.tv_cam {
                    let dist_m = proj.distance_m;
                    let tv = rrig.tv_cam.evaluate(dist_m, car_pos_phys, Vec3::ZERO, 1.0);
                    rrig.last_tv_frame = Some(tv);
                    eprintln!(
                        "TV camera active: cam_id={} zone={}/{} fov={:.1} deg (authored_dls={})",
                        tv.active_cam_id,
                        tv.zone_index + 1,
                        tv.total_zones,
                        tv.fov_deg,
                        tv.authored_dls
                    );
                    Camera::look_at(tv.eye_render, tv.target_render, tv.fov_deg)
                } else {
                    rrig.last_tv_frame = None;
                    compute_chase_camera_from_pose(
                        pose.body_render_mat,
                        pose.render_cog_pos,
                        pose.render_forward,
                        scene.car_ini.as_ref(),
                        scene.car_ground_offset_y,
                        aspect,
                        DriveCameraMode::Chase,
                        &mut eye,
                        &mut target,
                        10.0,
                    )
                };
                let car_vel_r =
                    pose.render_forward.normalize_or(Vec3::Z) * (pose.frame.speed_kmh / 3.6);
                sync_renderer_to_replay_pose_localized(
                    &mut renderer,
                    &rrig,
                    &pose,
                    car_vel_r,
                    0.25,
                    None,
                );
                cam_out
            } else if cli.open_menu {
                Camera::from_preset(cli.camera, scene.start_pose)
            } else {
                return Err("empty replay recording".into());
            };
            if cli.open_menu {
                let mut menu = LauncherMenu::new(
                    &cli.game_root,
                    cli.saves_dir.clone(),
                    Some(&rrig.player.recording.header.stage_spec),
                    Some(&rrig.player.recording.header.car_path),
                    &cli.condition,
                    !cli.no_countdown,
                    true,
                );
                if let Some(tab) = cli.menu_tab {
                    menu.active_tab = tab;
                }
                if rrig.player.recording.frames.is_empty() {
                    menu.status_message = Some("EMPTY REPLAY RECORDING (0 FRAMES)".to_string());
                }
                renderer.set_ui_locale(menu.build_ui_locale_labels());
                sync_menu_turntable_for_screenshot(&cli.game_root, &mut menu, &mut renderer);
                renderer.set_hud(None);
                renderer.set_menu(Some(menu.to_overlay_state()));
            }
            let rgba = renderer.render_to_rgba8(cli.width, cli.height, &cam)?;
            log_render_stats(&renderer);
            save_png(out_path, cli.width, cli.height, &rgba)?;
            eprintln!("Saved replay screenshot {} (t={mid_t:.2}s)", out_path.display());
            return Ok(());
        }

        let mut menu = LauncherMenu::new(
            &cli.game_root,
            cli.saves_dir.clone(),
            Some(&rrig.player.recording.header.stage_spec),
            Some(&rrig.player.recording.header.car_path),
            &cli.condition,
            !cli.no_countdown,
            cli.open_menu,
        );
        if let Some(tab) = cli.menu_tab {
            menu.active_tab = tab;
        }
        if rrig.player.recording.frames.is_empty() {
            menu.status_message = Some("EMPTY REPLAY RECORDING (0 FRAMES)".to_string());
        }
        let initial_cam = Camera::from_preset(cli.camera, scene.start_pose);
        return run_window_app(cli, scene, None, Some(rrig), menu, initial_cam, None);
    }

    let mut menu = LauncherMenu::new(
        &cli.game_root,
        cli.saves_dir.clone(),
        cli.stage.as_deref(),
        cli.car.as_deref(),
        &cli.condition,
        !cli.no_countdown,
        cli.open_menu,
    );
    if let Some(tab) = cli.menu_tab {
        menu.active_tab = tab;
    }

    // Interactive CLI launch with `--stage` or `--car` (no `--screenshot`, `--drive-test`, or
    // `--menu`): open the window immediately and stream loading progress on a background thread.
    if cli.screenshot.is_none()
        && cli.drive_test_secs.is_none()
        && !cli.open_menu
        && (cli.stage.is_some() || cli.car.is_some())
    {
        let initial_scene = empty_scene_for_root(&cli.game_root);
        let initial_cam = Camera::from_preset(cli.camera, initial_scene.start_pose);
        return run_window_app(
            cli,
            initial_scene,
            None,
            None,
            menu,
            initial_cam,
            Some(InitialAsyncRequest::StartupCli),
        );
    }

    let voice_pack = menu.active_voice_pack_id();
    let pn_style = menu.active_pacenote_style();
    let pn_lead = menu.pacenote_lead_s;
    let (scene, mut rig) = if cli.stage.is_some() || cli.car.is_some() {
        build_scene_and_rig(&cli, Some((&voice_pack, &pn_style, pn_lead)))?
    } else {
        (empty_scene_for_root(&cli.game_root), None)
    };

    // Headless drive-test mode (supports `--record-replay <path.rbrrpl|path.rpl>` & `--ghost` too!)
    if let Some(duration_s) = cli.drive_test_secs {
        let rig = rig
            .as_mut()
            .ok_or("--drive-test requires both --stage and --car")?;
        let start_pos = rig.sim.state.cog_pos_phys;
        let record_as_rpl = rig.record_out_path.as_ref().is_some_and(|p| {
            p.extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("rpl"))
        });
        let mut rpl_recorder = RplInputRecorder::new();

        for _ in 0..120 {
            if record_as_rpl {
                let ctrl = RplControlFrame {
                    brake: 0.8,
                    ..RplControlFrame::default()
                };
                let q = RplControlFrame::from_quantized(ctrl.quantize());
                let settle_in = CarInputs {
                    brake: q.brake,
                    auto_shift: false,
                    ..CarInputs::default()
                };
                rig.sim.step_fixed_once(&rig.stage_collision, settle_in);
                rpl_recorder.push_frame(ctrl, rig.sim.state.car_origin_phys.into());
            } else {
                let settle_in = CarInputs {
                    brake: 0.8,
                    auto_shift: true,
                    ..CarInputs::default()
                };
                rig.sim.step_fixed(&rig.stage_collision, settle_in, FIXED_DT);
            }
        }
        let settled_pos = rig.sim.state.cog_pos_phys;

        let total_steps = (duration_s / FIXED_DT).round() as usize;
        let mut peak_kmh = 0.0f32;
        let mut surfaces_seen = Vec::<String>::new();
        let mut pacenotes_called = Vec::<String>::new();
        let mut drive_test_effect_frames: Vec<([WheelEffectInput; 4], Vec3, f32)> = Vec::new();
        let capture_effects = cli.screenshot.is_some();
        let mut drive_test_recorded_finish = false;

        for step in 0..total_steps {
            let mut inp = driveline_autopilot(rig);
            if record_as_rpl {
                let max_gear = rig.sim.config.drive.gear_ratios.len().saturating_sub(1);
                let mut flags = 0u8;
                if rig.sim.state.shift_cooldown_s <= 0.0 && rig.sim.state.gear_engaged {
                    let rpm = rig.sim.state.engine_rpm;
                    let limit = rig.sim.config.engine.rpm_limit;
                    if rpm > limit * 0.90 && rig.sim.state.gear_idx < max_gear {
                        flags |= RPL_FLAG_SHIFT_UP;
                        rig.sim.shift_up();
                    } else if rpm < limit * 0.36 && rig.sim.state.gear_idx > 2 {
                        flags |= RPL_FLAG_SHIFT_DOWN;
                        rig.sim.shift_down();
                    }
                }
                // Retail `.rpl` `byte[3]` polarity (`RBR!0x0048d139`) is `-1 = left, +1 = right`;
                // negate at the `CarInputs` (`+1 = left`) boundary on both encode and feedback.
                let ctrl = RplControlFrame {
                    throttle: inp.throttle,
                    brake: inp.brake,
                    steer: -inp.steer,
                    handbrake: inp.handbrake,
                    clutch: inp.clutch,
                    flags,
                    ..RplControlFrame::default()
                };
                let q = RplControlFrame::from_quantized(ctrl.quantize());
                inp = CarInputs {
                    throttle: q.throttle,
                    brake: q.brake,
                    steer: -q.steer,
                    handbrake: q.handbrake,
                    clutch: q.clutch,
                    auto_shift: false,
                    ..CarInputs::default()
                };
                rig.last_inputs = inp;
                rig.sim.step_fixed_once(&rig.stage_collision, inp);
                rpl_recorder.push_frame(ctrl, rig.sim.state.car_origin_phys.into());
            } else {
                rig.last_inputs = inp;
                rig.sim.step_fixed(&rig.stage_collision, inp, FIXED_DT);
            }

            if let Some(dt_session) = drive_test_session_step_dt(step, total_steps) {
                if capture_effects && total_steps.saturating_sub(step) <= 1200 {
                    drive_test_effect_frames.push((
                        build_wheel_effect_inputs(
                            &rig.sim,
                            scene.car_ini.as_ref(),
                            scene.car_ground_offset_y,
                        ),
                        phys_to_render(rig.sim.state.linear_vel_phys),
                        dt_session,
                    ));
                }
                let events = rig.session.update(&rig.sim.state, &inp, dt_session);
                if matches!(rig.session.phase, StagePhase::Running) {
                    rig.recorder.record_step(
                        rig.session.race_time_s,
                        &rig.sim.state,
                        &inp,
                        dt_session,
                    );
                } else if !drive_test_recorded_finish
                    && let StagePhase::Finished(res) = &rig.session.phase
                {
                    drive_test_recorded_finish = true;
                    rig.recorder
                        .record_final_step(res.raw_time_s, &rig.sim.state, &inp);
                }
                for ev in &events {
                    if let StageEvent::PaceNoteAudio { label, clips } = ev {
                        pacenotes_called.push(format!("{label} ({} clips)", clips.len()));
                    }
                }
                let wheel_surfs = wheel_surface_types(rig);
                if let Some(audio) = rig.audio.as_mut() {
                    audio.update_vehicle_detailed(
                        &rig.sim.state,
                        &inp,
                        wheel_surfs,
                        false,
                        4.5,
                        165.0,
                        0.0,
                    );
                    audio.handle_stage_events(&events);
                }
                if let Some(telem) = rig.telemetry.as_mut() {
                    telem.send_live(&rig.session, &rig.sim.state, &inp, dt_session);
                }
            }

            peak_kmh = peak_kmh.max(rig.sim.state.speed_kmh);
            let sname = rig.sim.state.current_surface_name();
            if sname != "Air" && !surfaces_seen.iter().any(|s| s == sname) {
                surfaces_seen.push(sname.to_string());
            }
            if step % 300 == 0 || step + 1 == total_steps {
                let grounded = rig.sim.state.wheels.iter().filter(|w| w.grounded).count();
                let active_pn = rig.session.display_pacenote().map_or_else(
                    || "-".to_string(),
                    |p| format!("{} ({:.0}m)", p.label, p.distance_ahead_m),
                );
                eprintln!(
                    "  [drive-test t={:4.1}s] speed={:5.1} km/h | G{} | {:4.0} RPM | grounded={}/4 | dist={:5.1} m | surf={} | note={}",
                    step as f32 * FIXED_DT,
                    rig.sim.state.speed_kmh,
                    rig.sim.state.gear_label(),
                    rig.sim.state.engine_rpm,
                    grounded,
                    (rig.sim.state.cog_pos_phys - settled_pos).length(),
                    sname,
                    active_pn,
                );
            }
        }

        if let Some(rpl_out) = &rig.record_out_path {
            if let Some(parent) = rpl_out.parent()
                && !parent.as_os_str().is_empty()
            {
                let _ = fs::create_dir_all(parent);
            }
            if record_as_rpl {
                let rpl = finalize_drive_test_rpl(&cli, rig, rpl_recorder);
                let bytes = rpl.encode_v8();
                fs::write(rpl_out, &bytes)?;
                eprintln!(
                    "Saved deterministic .rpl v8 {} (slot={}, {} RLE pkts = {} frames @ 300 Hz, {} bytes)",
                    rpl_out.display(),
                    rpl.car_slot,
                    rpl.packets.len(),
                    rpl.total_frames,
                    bytes.len(),
                );
            } else {
                if !drive_test_recorded_finish && matches!(rig.session.phase, StagePhase::Running) {
                    rig.recorder.record_final_step(
                        rig.session.race_time_s,
                        &rig.sim.state,
                        &rig.last_inputs,
                    );
                }
                let (final_raw_s, final_penalties_s) = match &rig.session.phase {
                    StagePhase::Finished(res) => (res.raw_time_s, res.penalties_s),
                    _ => (rig.session.race_time_s, rig.session.penalties_s),
                };
                let rec = rig.recorder.finish(final_raw_s, final_penalties_s);
                rec.save_to_file(rpl_out)?;
                eprintln!(
                    "Saved replay {} ({} frames, {:.2}s)",
                    rpl_out.display(),
                    rec.frames.len(),
                    rec.duration_s()
                );
            }
        }

        let end_dist = (rig.sim.state.cog_pos_phys - start_pos).length();
        let cog_end = rig.sim.state.render_cog_pos();
        eprintln!(
            "Drive-test complete ({duration_s:.1}s): distance={end_dist:.1} m, peak={peak_kmh:.1} km/h, final={:.1} km/h (G{}, {:.0} RPM), pos=({:.1},{:.1},{:.1}), surfaces={:?}, pacenotes={:?}",
            rig.sim.state.speed_kmh,
            rig.sim.state.gear_label(),
            rig.sim.state.engine_rpm,
            cog_end.x,
            cog_end.y,
            cog_end.z,
            surfaces_seen,
            pacenotes_called,
        );

        if let Some(out_path) = &cli.screenshot {
            let mut renderer = Renderer::new_headless_with_config(
                &scene,
                RendererConfig {
                    msaa_samples: cli.msaa_samples,
                    bloom_enabled: cli.bloom_enabled,
                    ..RendererConfig::default()
                },
            )?;
            let cam_mode = if cli.tv_cam {
                DriveCameraMode::TracksideTv
            } else {
                match cli.camera {
                    CameraPreset::Car => DriveCameraMode::TracksideHero,
                    _ => DriveCameraMode::Chase,
                }
            };
            rig.cam_mode = cam_mode;
            for (wheels_fx, vel_r, dt_fx) in &drive_test_effect_frames {
                renderer.update_effects(wheels_fx, *dt_fx);
                renderer.update_precipitation(*dt_fx, *vel_r);
                renderer.update_windscreen(
                    *dt_fx,
                    WindscreenOverlayInput {
                        visible: cam_mode.has_windscreen(),
                        precip_intensity: rig.weather_preset.precipitation_intensity,
                        is_snow: rig.weather_preset.kind.is_snow(),
                        speed_mps: vel_r.length(),
                        water_depth_m: rig.sim.state.water_depth_m,
                        wiper_angle_rad: rig.sim.state.wiper_angle_rad,
                        wipers_active: rig.sim.state.wiper_active,
                        crack_damage: rig.sim.state.damage.windshield_damage,
                    },
                );
            }
            renderer.set_ui_locale(menu.build_ui_locale_labels());
            sync_renderer_to_sim_localized(
                &mut renderer,
                rig,
                None,
                None,
                None,
                &menu.bindings,
                Some(&menu),
            );
            let mut eye = Vec3::NAN;
            let mut target = Vec3::NAN;
            let aspect = cli.width as f32 / cli.height.max(1) as f32;
            let cam = if cam_mode == DriveCameraMode::TracksideTv {
                let dist_m = rig.session.projection.distance_m;
                let tv = rig.tv_cam.evaluate(
                    dist_m,
                    rig.sim.state.cog_pos_phys,
                    rig.sim.state.linear_vel_phys,
                    1.0,
                );
                eprintln!(
                    "Drive-test TV camera: cam_id={} zone={}/{} fov={:.1} deg (authored_dls={})",
                    tv.active_cam_id,
                    tv.zone_index + 1,
                    tv.total_zones,
                    tv.fov_deg,
                    tv.authored_dls
                );
                Camera::look_at(tv.eye_render, tv.target_render, tv.fov_deg)
            } else {
                compute_chase_camera(
                    &rig.sim,
                    scene.car_ini.as_ref(),
                    scene.car_ground_offset_y,
                    aspect,
                    cam_mode,
                    &mut eye,
                    &mut target,
                    10.0,
                )
            };
            let rgba = renderer.render_to_rgba8(cli.width, cli.height, &cam)?;
            log_render_stats(&renderer);
            save_png(out_path, cli.width, cli.height, &rgba)?;
            eprintln!(
                "Saved drive-test screenshot {} ({}x{})",
                out_path.display(),
                cli.width,
                cli.height
            );
        }
        return Ok(());
    }

    let initial_cam = Camera::from_preset(cli.camera, scene.start_pose);

    if let Some(out_path) = &cli.screenshot {
        let t0 = Instant::now();
        let mut renderer = Renderer::new_headless_with_config(
            &scene,
            RendererConfig {
                msaa_samples: cli.msaa_samples,
                bloom_enabled: cli.bloom_enabled,
                ..RendererConfig::default()
            },
        )?;
        renderer.set_ui_locale(menu.build_ui_locale_labels());
        if let Some(r) = &rig {
            sync_renderer_to_sim_localized(
                &mut renderer,
                r,
                None,
                None,
                None,
                &menu.bindings,
                Some(&menu),
            );
        }
        if menu.open {
            sync_menu_turntable_for_screenshot(&cli.game_root, &mut menu, &mut renderer);
            renderer.set_hud(None);
            renderer.set_menu(Some(menu.to_overlay_state()));
        }
        eprintln!(
            "GPU: {} | hardware BC compression: {}",
            renderer.adapter_name(),
            renderer.supports_bc()
        );
        let rgba = renderer.render_to_rgba8(cli.width, cli.height, &initial_cam)?;
        log_render_stats(&renderer);
        save_png(out_path, cli.width, cli.height, &rgba)?;
        eprintln!(
            "Saved {} ({}x{}) in {:.2}s",
            out_path.display(),
            cli.width,
            cli.height,
            t0.elapsed().as_secs_f32()
        );
        return Ok(());
    }

    run_window_app(cli, scene, rig, None, menu, initial_cam, None)
}

enum InitialAsyncRequest {
    StartupCli,
    ReplayPath(PathBuf),
}

fn run_window_app(
    cli: CliArgs,
    scene: SceneData,
    mut rig: Option<DrivingRig>,
    mut replay_rig: Option<ReplayRig>,
    mut menu: LauncherMenu,
    initial_cam: Camera,
    initial_async: Option<InitialAsyncRequest>,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut input_mgr = InputManager::new_with_game_root(true, Some(&cli.game_root));
    if menu.saves_dir.join("controls.ini").is_file() {
        input_mgr.set_filter_config(menu.input_filter);
    } else {
        menu.input_filter = input_mgr.filter_config();
    }
    input_mgr.set_bindings(menu.bindings.clone());
    if let Some(r) = rig.as_mut() {
        r.sim.ffb_settings = menu.ffb_settings;
        r.launching_profile_name = menu.active_profile_name().to_string();
        r.session.set_fidelity_mode(menu.fidelity_mode);
        r.virtual_mirror_enabled = menu.hud_config.show_virtual_mirror;
    }
    if let Some(rr) = replay_rig.as_mut() {
        rr.virtual_mirror_enabled = menu.hud_config.show_virtual_mirror;
    }
    // Lightweight frontend AudioEngine when opening directly into `--menu` or async startup with no
    // stage AudioEngine active yet.
    let menu_audio = if rig.is_none() && replay_rig.is_none() && !cli.no_audio {
        let mut eng = AudioEngine::new(&cli.game_root, "frontend", false);
        eng.set_vehicle_paused(true);
        eng.set_music_mode(MusicMode::Frontend);
        Some(eng)
    } else {
        None
    };

    let event_loop = EventLoop::new()?;
    let width = cli.width;
    let height = cli.height;
    let initial_hud_config = menu.hud_config;
    let mut app = ViewerApp {
        cli,
        scene,
        rig,
        replay_rig,
        menu_audio,
        menu,
        prev_applied_hud_config: initial_hud_config,
        input_mgr,
        camera: initial_cam,
        width,
        height,
        surface_lifecycle: SurfaceLifecycle::new(width, height),
        window: None,
        surface: None,
        surface_config: None,
        renderer: None,
        keys_down: HashSet::new(),
        mouse_dragging: false,
        last_cursor: None,
        turntable_dragging: false,
        turntable_last_cursor: None,
        turntable_orbit: TurntableOrbitState::default(),
        turntable_loader: CarTurntableLoader::default(),
        mouse_pos: (0.0, 0.0),
        menu_wheel_accum: 0.0,
        window_focused: true,
        pause_menu_open: false,
        pause_menu_selected: 0,
        pause_menu_hovered: None,
        pacenote_editor: None,
        stage_results_dismissed: false,
        school_tracker: None,
        prev_cam_eye: None,
        asset_cache: Arc::new(AssetCache::new(DEFAULT_MAX_CACHE_BYTES)),
        vfs_cache: WarmVfsCache::default(),
        async_loading: true,
        active_load: None,
        last_frame: Instant::now(),
        last_title_update: Instant::now(),
        last_window_title: String::new(),
    };
    if let Some(req) = initial_async {
        match req {
            InitialAsyncRequest::StartupCli => app.start_startup_cli_async_load(),
            InitialAsyncRequest::ReplayPath(path) => app.start_replay_path_async_load(path, false),
        }
    }
    event_loop.run_app(&mut app)?;
    Ok(())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SurfaceLifecycleAction {
    Configure { width: u32, height: u32 },
    Suspend,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SurfaceAcquireOutcome {
    Render { reconfigure_after_present: bool },
    Reconfigure { width: u32, height: u32 },
    Suspend,
    SkipFrame,
    ExitApp,
}

/// Pure swapchain lifecycle state machine handling minimized `0x0` suspension, `max_texture_dimension_2d`
/// clamping, `OutOfMemory` clean exit, `Lost`/`Outdated`/suboptimal refresh, and `Timeout`/`Other` skips.
#[derive(Debug, Clone, Copy)]
struct SurfaceLifecycle {
    width: u32,
    height: u32,
    configured: bool,
}

impl SurfaceLifecycle {
    const fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            configured: false,
        }
    }

    fn on_resize(
        &mut self,
        raw_width: u32,
        raw_height: u32,
        max_texture_dim: u32,
    ) -> SurfaceLifecycleAction {
        if raw_width == 0 || raw_height == 0 {
            self.configured = false;
            return SurfaceLifecycleAction::Suspend;
        }
        let max_dim = max_texture_dim.max(1);
        self.width = raw_width.min(max_dim);
        self.height = raw_height.min(max_dim);
        self.configured = true;
        SurfaceLifecycleAction::Configure {
            width: self.width,
            height: self.height,
        }
    }

    const fn should_render(&self) -> bool {
        self.configured && self.width > 0 && self.height > 0
    }

    fn on_surface_result(
        &mut self,
        result: Result<bool, &wgpu::SurfaceError>,
        inner_width: u32,
        inner_height: u32,
        max_texture_dim: u32,
    ) -> SurfaceAcquireOutcome {
        match result {
            Ok(suboptimal) => SurfaceAcquireOutcome::Render {
                reconfigure_after_present: suboptimal,
            },
            Err(wgpu::SurfaceError::OutOfMemory) => {
                self.configured = false;
                SurfaceAcquireOutcome::ExitApp
            }
            Err(wgpu::SurfaceError::Lost | wgpu::SurfaceError::Outdated) => {
                match self.on_resize(inner_width, inner_height, max_texture_dim) {
                    SurfaceLifecycleAction::Configure { width, height } => {
                        SurfaceAcquireOutcome::Reconfigure { width, height }
                    }
                    SurfaceLifecycleAction::Suspend => SurfaceAcquireOutcome::Suspend,
                }
            }
            Err(wgpu::SurfaceError::Timeout | wgpu::SurfaceError::Other) => {
                SurfaceAcquireOutcome::SkipFrame
            }
        }
    }
}

const TURNTABLE_DEBOUNCE_MS: u64 = 120;
const TURNTABLE_IDLE_RESUME_S: f32 = 2.5;
const TURNTABLE_AUTO_SPIN_RAD_S: f32 = 0.30;

/// Loads a preview-only car `.sgc` into an isolated `SceneData` for the Launcher/Garage 3D
/// turntable without touching any loaded stage scene.
fn load_turntable_preview_scene_sync(
    game_root: &Path,
    key: &TurntableCarKey,
    asset_cache: &AssetCache,
    cancel: Option<&AtomicBool>,
) -> std::result::Result<SceneData, RenderError> {
    let mut scene = SceneData::new();
    scene.game_root = Some(game_root.to_path_buf());
    let mut opts = CarLoadOptions::new(&key.sgc_path);
    opts.tyre = key.tyre;
    opts.dynamic_car = true;
    opts.preview_only = true;
    load_car_into_scene_with_cache(
        game_root,
        &opts,
        &mut scene,
        &mut |_, _| {},
        cancel,
        asset_cache,
    )?;
    Ok(scene)
}

/// Synchronously populates the 3D car turntable for headless `--screenshot --menu` captures.
fn sync_menu_turntable_for_screenshot(
    game_root: &Path,
    menu: &mut LauncherMenu,
    renderer: &mut Renderer,
) {
    if let Some((key, _)) = menu.desired_turntable_car() {
        match load_turntable_preview_scene_sync(game_root, &key, global_asset_cache(), None) {
            Ok(car_scene) => {
                renderer.set_turntable_car(key, &car_scene, (Vec3::ZERO, Vec3::ZERO));
                let (camber, front_ride, rear_ride) = menu.garage_turntable_stance();
                renderer.set_turntable_pose(TurntablePose {
                    headlights: menu.preview_headlights,
                    front_camber_rad: camber,
                    front_ride_delta_m: front_ride,
                    rear_ride_delta_m: rear_ride,
                    ..TurntablePose::default()
                });
                menu.preview_has_model = renderer.has_turntable_car();
                menu.preview_loading = false;
                menu.preview_error = None;
            }
            Err(err) => {
                menu.preview_has_model = false;
                menu.preview_loading = false;
                menu.preview_error = Some(format!("3D PREVIEW UNAVAILABLE: {err}"));
            }
        }
    }
}

/// Interactive camera orbit, zoom, and idle auto-spin controller for the 3D car turntable.
#[derive(Debug, Clone, Copy)]
struct TurntableOrbitState {
    yaw_rad: f32,
    pitch_rad: f32,
    zoom_factor: f32,
    idle_timer_s: f32,
}

impl Default for TurntableOrbitState {
    fn default() -> Self {
        let def = TurntablePose::default();
        Self {
            yaw_rad: def.yaw_rad,
            pitch_rad: def.pitch_rad,
            zoom_factor: def.zoom_factor,
            idle_timer_s: TURNTABLE_IDLE_RESUME_S,
        }
    }
}

impl TurntableOrbitState {
    fn reset(&mut self) {
        let def = TurntablePose::default();
        self.yaw_rad = def.yaw_rad;
        self.pitch_rad = def.pitch_rad;
        self.zoom_factor = def.zoom_factor;
        self.idle_timer_s = 0.0;
    }

    fn apply_drag_delta(&mut self, dx_phys: f64, dy_phys: f64, scale_factor: f64) {
        let inv_scale = if scale_factor.is_finite() && scale_factor > 0.0 {
            (1.0 / scale_factor) as f32
        } else {
            1.0
        };
        let dx = if dx_phys.is_finite() {
            dx_phys as f32 * inv_scale
        } else {
            0.0
        };
        let dy = if dy_phys.is_finite() {
            dy_phys as f32 * inv_scale
        } else {
            0.0
        };
        self.yaw_rad = (self.yaw_rad + dx * 0.0085).rem_euclid(std::f32::consts::TAU);
        self.pitch_rad = (self.pitch_rad + dy * 0.0065).clamp(0.06, 0.78);
        self.idle_timer_s = 0.0;
    }

    fn apply_zoom_units(&mut self, scroll_units: f32) {
        if !scroll_units.is_finite() {
            return;
        }
        self.zoom_factor = (self.zoom_factor * (1.0 - scroll_units * 0.10)).clamp(0.65, 1.85);
    }

    fn step(&mut self, dt: f32, dragging: bool) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        if dragging {
            self.idle_timer_s = 0.0;
            return;
        }
        self.idle_timer_s = (self.idle_timer_s + dt).min(TURNTABLE_IDLE_RESUME_S + 1.0);
        if self.idle_timer_s >= TURNTABLE_IDLE_RESUME_S {
            self.yaw_rad =
                (self.yaw_rad + dt * TURNTABLE_AUTO_SPIN_RAD_S).rem_euclid(std::f32::consts::TAU);
        }
    }
}

struct TurntableLoadJob {
    key: TurntableCarKey,
    generation: u64,
    cancel: Arc<AtomicBool>,
    rx: mpsc::Receiver<(u64, std::result::Result<SceneData, RenderError>)>,
}

/// Debounced background loader for the Launcher/Garage 3D car turntable (`0 ms` initial load,
/// `120 ms` scroll debounce, `AtomicBool` cancellation + `generation` filtering).
#[derive(Default)]
struct CarTurntableLoader {
    desired_key: Option<TurntableCarKey>,
    pending_since: Option<Instant>,
    loaded_key: Option<TurntableCarKey>,
    next_gen: u64,
    active_job: Option<TurntableLoadJob>,
    last_error: Option<String>,
}

impl CarTurntableLoader {
    fn is_loading(&self) -> bool {
        self.active_job.is_some()
            || (self.desired_key.is_some()
                && self.desired_key != self.loaded_key
                && self.pending_since.is_some())
    }

    fn cancel_and_clear(&mut self) {
        if let Some(job) = self.active_job.take() {
            job.cancel.store(true, Ordering::Relaxed);
        }
        self.desired_key = None;
        self.pending_since = None;
        self.loaded_key = None;
        self.last_error = None;
    }

    fn sync_and_poll_with_spawner<F>(
        &mut self,
        desired: Option<TurntableCarKey>,
        now: Instant,
        mut spawn_worker: F,
    ) -> Option<(TurntableCarKey, SceneData)>
    where
        F: FnMut(
            TurntableCarKey,
            u64,
            Arc<AtomicBool>,
            mpsc::Sender<(u64, std::result::Result<SceneData, RenderError>)>,
        ),
    {
        // Keep the current loaded car warm across tab switches (e.g. SingleStage -> Rally -> Garage)
        // while cancelling any in-flight job whose target is no longer desired.
        if let Some(ref want) = desired {
            if self.desired_key.as_ref() != Some(want) {
                self.desired_key = Some(want.clone());
                self.last_error = None;
                if let Some(job) = self.active_job.as_ref()
                    && &job.key != want
                {
                    job.cancel.store(true, Ordering::Relaxed);
                    self.active_job = None;
                }
                if self.loaded_key.as_ref() != Some(want) {
                    self.pending_since = Some(now);
                } else {
                    self.pending_since = None;
                }
            }
        } else {
            self.desired_key = None;
            self.pending_since = None;
            if let Some(job) = self.active_job.take() {
                job.cancel.store(true, Ordering::Relaxed);
            }
        }

        // Poll active background worker (non-blocking).
        let mut completed: Option<(TurntableCarKey, SceneData)> = None;
        let mut job_done = false;
        if let Some(job) = self.active_job.as_ref() {
            match job.rx.try_recv() {
                Ok((reply_gen, result)) => {
                    job_done = true;
                    if reply_gen == job.generation && self.desired_key.as_ref() == Some(&job.key) {
                        match result {
                            Ok(scene) => {
                                self.loaded_key = Some(job.key.clone());
                                self.last_error = None;
                                completed = Some((job.key.clone(), scene));
                            }
                            Err(RenderError::Cancelled) => {}
                            Err(err) => {
                                self.last_error = Some(format!("3D PREVIEW UNAVAILABLE: {err}"));
                            }
                        }
                    }
                }
                Err(mpsc::TryRecvError::Empty) => {}
                Err(mpsc::TryRecvError::Disconnected) => {
                    job_done = true;
                }
            }
        }
        if job_done {
            self.active_job = None;
        }

        // Launch a new background worker once debounce expires (0 ms initial, 120 ms when switching).
        if self.active_job.is_none()
            && let Some(key) = self.desired_key.clone()
            && self.loaded_key.as_ref() != Some(&key)
            && let Some(since) = self.pending_since
        {
            let debounce = if self.loaded_key.is_none() {
                Duration::ZERO
            } else {
                Duration::from_millis(TURNTABLE_DEBOUNCE_MS)
            };
            if now.saturating_duration_since(since) >= debounce {
                self.pending_since = None;
                self.next_gen = self.next_gen.wrapping_add(1);
                let generation = self.next_gen;
                let cancel = Arc::new(AtomicBool::new(false));
                let (tx, rx) = mpsc::channel();
                spawn_worker(key.clone(), generation, Arc::clone(&cancel), tx);
                self.active_job = Some(TurntableLoadJob {
                    key,
                    generation,
                    cancel,
                    rx,
                });
            }
        }

        completed
    }

    fn sync_and_poll(
        &mut self,
        game_root: &Path,
        desired: Option<TurntableCarKey>,
        asset_cache: &Arc<AssetCache>,
        now: Instant,
    ) -> Option<(TurntableCarKey, SceneData)> {
        let root_owned = game_root.to_path_buf();
        let cache_owned = Arc::clone(asset_cache);
        self.sync_and_poll_with_spawner(desired, now, |key, generation, cancel, tx| {
            let root_bg = root_owned.clone();
            let cache_bg = Arc::clone(&cache_owned);
            let tx_bg = tx.clone();
            let spawn_res = std::thread::Builder::new()
                .name("rbr-turntable-loader".to_string())
                .spawn(move || {
                    let res = load_turntable_preview_scene_sync(
                        &root_bg,
                        &key,
                        &cache_bg,
                        Some(&cancel),
                    );
                    let _ = tx_bg.send((generation, res));
                });
            if spawn_res.is_err() {
                let _ = tx.send((
                    generation,
                    Err(RenderError::Gpu(
                        "failed to spawn turntable preview thread".to_string(),
                    )),
                ));
            }
        })
    }
}

struct PaceNoteEditorSession {
    selected_row: usize,
    /// `0` = ALL categories, `1..=N` = `catalog.categories()[category_idx - 1]`.
    category_idx: usize,
    dirty: bool,
    has_saved_override: bool,
    confirm_reset: bool,
    status_message: Option<String>,
    status_tone: MenuTone,
    hovered: Option<PaceNoteEditorHit>,
    wheel_accum: f32,
}

fn editor_palette_for_category(catalog: &PaceNoteCatalog, category_idx: usize) -> (String, Vec<u32>) {
    if category_idx == 0 {
        return (
            "ALL".to_string(),
            catalog.all_notes().into_iter().map(|d| d.id).collect(),
        );
    }
    let cats = catalog.categories();
    if let Some(&cat) = cats.get(category_idx - 1) {
        (
            cat.label().to_string(),
            catalog
                .notes_in_category(cat)
                .into_iter()
                .map(|d| d.id)
                .collect(),
        )
    } else {
        (
            "ALL".to_string(),
            catalog.all_notes().into_iter().map(|d| d.id).collect(),
        )
    }
}

fn editor_category_index_for_note(catalog: &PaceNoteCatalog, note_id: u32) -> usize {
    let Some(def) = catalog.get(note_id) else {
        return 0;
    };
    let cats = catalog.categories();
    cats.iter()
        .position(|&c| c == def.category)
        .map_or(0, |i| i + 1)
}

fn nearest_pacenote_row(notes: &[DlsCalloutNote], car_dist_m: f32) -> usize {
    if notes.is_empty() {
        return 0;
    }
    let mut best_idx = 0usize;
    let mut best_delta = f32::INFINITY;
    for (i, n) in notes.iter().enumerate() {
        let d = (n.distance_m - car_dist_m).abs();
        if d < best_delta {
            best_delta = d;
            best_idx = i;
        }
    }
    best_idx
}

struct ViewerApp {
    cli: CliArgs,
    scene: SceneData,
    rig: Option<DrivingRig>,
    replay_rig: Option<ReplayRig>,
    menu_audio: Option<AudioEngine>,
    menu: LauncherMenu,
    prev_applied_hud_config: HudCustomization,
    input_mgr: InputManager,
    camera: Camera,
    width: u32,
    height: u32,
    surface_lifecycle: SurfaceLifecycle,
    window: Option<Arc<Window>>,
    surface: Option<wgpu::Surface<'static>>,
    surface_config: Option<wgpu::SurfaceConfiguration>,
    renderer: Option<Renderer>,
    keys_down: HashSet<KeyCode>,
    mouse_dragging: bool,
    last_cursor: Option<(f64, f64)>,
    turntable_dragging: bool,
    turntable_last_cursor: Option<(f64, f64)>,
    turntable_orbit: TurntableOrbitState,
    turntable_loader: CarTurntableLoader,
    mouse_pos: (f32, f32),
    menu_wheel_accum: f32,
    window_focused: bool,
    pause_menu_open: bool,
    pause_menu_selected: usize,
    pause_menu_hovered: Option<usize>,
    pacenote_editor: Option<PaceNoteEditorSession>,
    stage_results_dismissed: bool,
    school_tracker: Option<SchoolTriggerSession>,
    prev_cam_eye: Option<Vec3>,
    asset_cache: Arc<AssetCache>,
    vfs_cache: WarmVfsCache,
    async_loading: bool,
    active_load: Option<ActiveAsyncLoad>,
    last_frame: Instant,
    last_title_update: Instant,
    last_window_title: String,
}

/// Applies the transactional outcome of a `MenuCommand::LaunchDrive` build, committing the staged
/// run mode and allocating a fresh one-shot attempt token only on `Ok`, or cancelling the staged
/// launch on `Err` while leaving the retained rig's mode and attempt token untouched.
fn apply_launch_drive_outcome<T, E: std::fmt::Display>(
    menu: &mut LauncherMenu,
    stage_results_dismissed: &mut bool,
    result: std::result::Result<T, E>,
) -> Option<(T, Option<u64>)> {
    match result {
        Ok(payload) => {
            let committed_token = menu.commit_launched_drive();
            *stage_results_dismissed = false;
            Some((payload, committed_token))
        }
        Err(err) => {
            menu.cancel_pending_launch();
            menu.open = true;
            menu.status_message = Some(format!("LOAD FAILED: {err}"));
            None
        }
    }
}

/// Resolves the retail `CSigOutsideAssistance` penalty rule (`RBR!0x00576710`) for the currently
/// committed launcher mode: Championship stages use the active campaign's `season_tier` (`1/2/3`
/// -> `+10/+20/+35 s`), while non-campaign modes default to Safe/Off (`+10 s`).
fn outside_assistance_rule_for_menu(menu: &LauncherMenu) -> OutsideAssistanceRule {
    if menu.active_run_mode == ActiveRunMode::RallyCampaign {
        let tier = menu
            .active_campaign
            .as_ref()
            .map_or(menu.season_tier, |c| c.season_tier);
        OutsideAssistanceRule::SeasonTier(tier)
    } else {
        OutsideAssistanceRule::DamageOffOrSafe
    }
}

/// Updates the active Rally School exercise tracker on a `Running` physics tick (passing the 3D
/// car-to-spline offset for retail `B1`/`A5` `< 2.0 m` L-infinity yard stops) and immediately
/// completes `session` when an authored type-4 stop gate accepts the stop (`RBR!0x00498e10` ->
/// `0x00499110`).
#[allow(clippy::too_many_arguments)]
fn step_school_tracker_and_maybe_finish(
    session: &mut StageSession,
    tracker: Option<&mut SchoolTriggerSession>,
    car_pos_phys: Vec3,
    speed_kmh: f32,
    yaw_rate_rad_s: f32,
    inputs: &CarInputs,
    dt: f32,
    events: &mut Vec<StageEvent>,
) -> bool {
    let Some(tracker) = tracker else {
        return false;
    };
    let spline_offset = (car_pos_phys - session.projection.nearest_point).to_array();
    tracker.update_with_pose_inputs(
        speed_kmh,
        yaw_rate_rad_s,
        inputs.throttle,
        inputs.brake,
        inputs.handbrake,
        Some(session.projection.distance_m),
        Some(spline_offset),
        session.is_off_track(),
        dt,
    );
    if matches!(session.phase, StagePhase::Running)
        && tracker.triggered_finish_event()
        && let Some(ev) = session.finish_now()
    {
        events.push(ev);
    }
    true
}

/// Evaluates the retail Rally School exercise grade (`RBR!0x004982e0` + `0x005a20b3`) for the
/// active Rally School lesson when submitting a completed stage finish in the viewer.
fn evaluate_viewer_school_grade(
    menu: &LauncherMenu,
    tracker: Option<&SchoolTriggerSession>,
    total_time_s: f32,
) -> Option<std::result::Result<rbr_gameplay::SchoolMedal, String>> {
    match (tracker, &menu.active_run_mode) {
        (Some(tracker), ActiveRunMode::RallySchool { lesson_idx }) => menu
            .school
            .lessons
            .get(*lesson_idx)
            .map(|lesson| tracker.evaluate_exercise_grade(total_time_s, lesson)),
        _ => None,
    }
}

/// Collects every car-panel index that transitioned `false -> true` on this frame and updates
/// `prev`, so simultaneous multi-panel breakoffs emit detach SFX for each newly detached panel.
fn take_newly_detached_panels(now: &[bool; 7], prev: &mut [bool; 7]) -> ([usize; 7], usize) {
    let mut out = [0usize; 7];
    let mut count = 0usize;
    for (pi, (&now_det, prev_det)) in now.iter().zip(prev.iter_mut()).enumerate() {
        if now_det && !*prev_det {
            out[count] = pi;
            count += 1;
        }
        *prev_det = now_det;
    }
    (out, count)
}

/// Maps a menu keypress to its UI SFX kind, suppressing all navigation/confirm sounds while
/// `awaiting_rebind` is capturing an arbitrary keybinding.
fn menu_key_ui_sfx(code: KeyCode, awaiting_rebind: bool) -> Option<UiSfxKind> {
    if awaiting_rebind {
        return None;
    }
    match code {
        KeyCode::ArrowUp | KeyCode::KeyW | KeyCode::PageUp => Some(UiSfxKind::CursorUp),
        KeyCode::ArrowDown | KeyCode::KeyS | KeyCode::PageDown => Some(UiSfxKind::CursorDown),
        KeyCode::Enter | KeyCode::Space => Some(UiSfxKind::Confirm),
        KeyCode::Escape | KeyCode::Backspace | KeyCode::Tab => Some(UiSfxKind::Back),
        KeyCode::ArrowLeft
        | KeyCode::ArrowRight
        | KeyCode::Digit1
        | KeyCode::Digit2
        | KeyCode::Digit3
        | KeyCode::Digit4
        | KeyCode::Digit5
        | KeyCode::Digit6
        | KeyCode::BracketLeft
        | KeyCode::BracketRight => Some(UiSfxKind::CursorUp),
        _ => None,
    }
}

impl ViewerApp {
    fn is_driving_controls_active(&self) -> bool {
        self.window_focused
            && self.input_mgr.window_focused()
            && !self.menu.open
            && !self.pause_menu_open
            && self.pacenote_editor.is_none()
            && self
                .rig
                .as_ref()
                .is_some_and(|r| r.cam_mode != DriveCameraMode::FreeFly)
    }

    fn play_ui_sfx(&mut self, kind: UiSfxKind) {
        if let Some(rig) = self.rig.as_mut()
            && !rig.audio_muted
            && let Some(audio) = rig.audio.as_mut()
        {
            audio.play_ui_sfx(kind);
        } else if let Some(rrig) = self.replay_rig.as_mut()
            && !rrig.audio_muted
            && let Some(audio) = rrig.audio.as_mut()
        {
            audio.play_ui_sfx(kind);
        } else if let Some(audio) = self.menu_audio.as_mut() {
            audio.play_ui_sfx(kind);
        }
    }

    fn build_pause_overlay(&self) -> Option<PauseMenuOverlay> {
        if !self.pause_menu_open {
            return None;
        }
        let stage_name = self
            .rig
            .as_ref()
            .map_or_else(|| "STAGE".to_string(), |r| r.session.stage_name.to_uppercase());
        let subtitle = self.rig.as_ref().map_or_else(
            || self.menu.tr_ui("PAUSED", "PAUSED"),
            |r| {
                format!(
                    "{}  |  {} {}  |  DMG {:.0}%",
                    r.sim.config.name.to_uppercase(),
                    self.menu.tr_ui("TIME", "TIME"),
                    format_stage_time(r.session.total_time_s()),
                    r.sim.state.damage.overall_damage_01() * 100.0
                )
            },
        );
        let cfh_penalty_s = self.rig.as_ref().map_or_else(
            || outside_assistance_rule_for_menu(&self.menu).penalty_s(),
            |r| r.session.outside_assistance_penalty_s(),
        );
        let (split1_km, split2_km) = self.rig.as_ref().map_or((None, None), |r| {
            let start = r.session.markers.start_m;
            let s1 = r
                .session
                .resolve_sector_target(PracticeSector::Split1)
                .map(|(d, _)| ((d - start).max(0.0)) * 0.001);
            let s2 = r
                .session
                .resolve_sector_target(PracticeSector::Split2)
                .map(|(d, _)| ((d - start).max(0.0)) * 0.001);
            (s1, s2)
        });
        let items = self
            .menu
            .build_pause_menu_items_with_splits(cfh_penalty_s, split1_km, split2_km);
        Some(PauseMenuOverlay {
            stage_name,
            subtitle,
            items,
            selected: self.pause_menu_selected,
            hovered: self.pause_menu_hovered,
        })
    }

    fn reset_mouse_drag(&mut self) {
        self.mouse_dragging = false;
        self.last_cursor = None;
    }

    fn reset_turntable_drag(&mut self) {
        self.turntable_dragging = false;
        self.turntable_last_cursor = None;
    }

    fn reset_replay_scrub_drag(&mut self) {
        if let Some(rrig) = self.replay_rig.as_mut() {
            if rrig.scrub_dragging {
                rrig.scrub_dragging = false;
                rrig.player.paused = rrig.scrub_was_paused;
            }
            rrig.theater_hovered = None;
        }
    }

    fn seek_replay_to(&mut self, target_t: f32) {
        let Some(rrig) = self.replay_rig.as_mut() else {
            return;
        };
        let raw_dur = rrig.player.duration_s();
        let dur = if raw_dur.is_finite() && raw_dur > 0.0 {
            raw_dur
        } else {
            0.0
        };
        let t = if target_t.is_finite() {
            target_t.clamp(0.0, dur)
        } else {
            0.0
        };
        rrig.player.time_s = t;
        rrig.prev_replay_time_s = t;
        rrig.prev_replay_pos_r = None;
        rrig.gear_shift_timer_s = 0.0;
        rrig.smooth_cam_eye = Vec3::NAN;
        rrig.smooth_cam_target = Vec3::NAN;
        rrig.replay_just_seeked = true;
        self.prev_cam_eye = None;
        rrig.tv_driveline_proj = None;
        rrig.tv_driveline_cursor = ReplayDrivelineCursor::default();
        rrig.tv_cam.reset();
        rrig.last_tv_frame = None;
        let dest_gear = rrig
            .player
            .recording
            .sample_at(t)
            .map_or(2, |f| f.gear_idx);
        if let Some(audio) = rrig.audio.as_mut() {
            audio.reset_stage_audio_with_gear(i32::from(dest_gear));
        }
        if let Some(renderer) = self.renderer.as_mut() {
            renderer.reset_triggered_characters();
            renderer.clear_windscreen();
        }
    }

    fn step_replay_frame(&mut self, forward: bool) {
        let target_t = {
            let Some(rrig) = self.replay_rig.as_mut() else {
                return;
            };
            let frames = &rrig.player.recording.frames;
            if frames.is_empty() {
                return;
            }
            rrig.player.paused = true;
            let cur = if rrig.player.time_s.is_finite() {
                rrig.player.time_s
            } else {
                0.0
            };
            if forward {
                let idx = frames.partition_point(|f| f.time_s <= cur + 1e-4);
                frames
                    .get(idx)
                    .map_or_else(|| rrig.player.duration_s(), |f| f.time_s)
            } else {
                let idx = frames
                    .partition_point(|f| f.time_s < cur - 1e-4)
                    .saturating_sub(1);
                frames[idx].time_s
            }
        };
        self.seek_replay_to(target_t);
    }

    fn set_replay_camera(&mut self, mode: DriveCameraMode) {
        if let Some(rrig) = self.replay_rig.as_mut() {
            rrig.cam_mode = mode;
            rrig.smooth_cam_eye = Vec3::NAN;
            rrig.smooth_cam_target = Vec3::NAN;
            rrig.tv_cam.reset();
            if mode != DriveCameraMode::TracksideTv {
                rrig.last_tv_frame = None;
            }
        }
        self.prev_cam_eye = None;
        self.reset_mouse_drag();
    }

    fn toggle_replay_clean_video(&mut self) {
        let entering_clean = {
            let Some(rrig) = self.replay_rig.as_mut() else {
                return;
            };
            rrig.clean_video = !rrig.clean_video;
            rrig.show_restore_pill = false;
            rrig.theater_hovered = None;
            rrig.clean_video
        };
        if entering_clean {
            self.reset_replay_scrub_drag();
        }
    }

    fn handle_replay_mouse_press_headless(&mut self) -> bool {
        if self.active_load.is_some() || self.menu.open || self.pause_menu_open {
            return false;
        }
        let hit = {
            let Some(rrig) = self.replay_rig.as_ref() else {
                return false;
            };
            let overlay = build_replay_theater_overlay_localized(rrig, Some(&self.menu));
            replay_theater_hit_test((self.width, self.height), self.mouse_pos, &overlay)
        };
        let Some(hit) = hit else {
            return false;
        };
        match hit {
            ReplayTheaterHit::TimelineScrub(frac) => {
                let target_t = {
                    let Some(rrig) = self.replay_rig.as_mut() else {
                        return false;
                    };
                    rrig.scrub_was_paused = rrig.player.paused;
                    rrig.player.paused = true;
                    rrig.scrub_dragging = true;
                    rrig.theater_hovered = Some(ReplayTheaterHit::TimelineScrub(frac));
                    frac * rrig.player.duration_s().max(0.0)
                };
                self.seek_replay_to(target_t);
                true
            }
            ReplayTheaterHit::PlayPause => {
                if let Some(rrig) = self.replay_rig.as_mut() {
                    rrig.player.paused = !rrig.player.paused;
                }
                self.play_ui_sfx(UiSfxKind::Confirm);
                true
            }
            ReplayTheaterHit::StepBack => {
                self.step_replay_frame(false);
                self.play_ui_sfx(UiSfxKind::Confirm);
                true
            }
            ReplayTheaterHit::StepForward => {
                self.step_replay_frame(true);
                self.play_ui_sfx(UiSfxKind::Confirm);
                true
            }
            ReplayTheaterHit::Speed(idx) => {
                if let (Some(rrig), Some(&spd)) =
                    (self.replay_rig.as_mut(), REPLAY_SPEED_STEPS.get(idx))
                {
                    rrig.player.speed_scale = spd;
                }
                self.play_ui_sfx(UiSfxKind::Confirm);
                true
            }
            ReplayTheaterHit::CycleSpeed => {
                if let Some(rrig) = self.replay_rig.as_mut() {
                    let cur = rrig.player.speed_scale;
                    let next = REPLAY_SPEED_STEPS
                        .iter()
                        .copied()
                        .find(|&s| s > cur + 1e-3)
                        .unwrap_or(REPLAY_SPEED_STEPS[0]);
                    rrig.player.speed_scale = next;
                }
                self.play_ui_sfx(UiSfxKind::Confirm);
                true
            }
            ReplayTheaterHit::Camera(idx) => {
                if let Some(&mode) = DriveCameraMode::ALL.get(idx) {
                    self.set_replay_camera(mode);
                }
                self.play_ui_sfx(UiSfxKind::Confirm);
                true
            }
            ReplayTheaterHit::CycleCamera => {
                if let Some(next_mode) = self.replay_rig.as_ref().map(|r| r.cam_mode.next()) {
                    self.set_replay_camera(next_mode);
                }
                self.play_ui_sfx(UiSfxKind::Confirm);
                true
            }
            ReplayTheaterHit::ToggleCleanVideo => {
                self.toggle_replay_clean_video();
                self.play_ui_sfx(UiSfxKind::Confirm);
                true
            }
        }
    }

    fn handle_replay_mouse_move_headless(&mut self, mx: f32, my: f32) -> bool {
        self.mouse_pos = (mx, my);
        if self.active_load.is_some() || self.menu.open || self.pause_menu_open {
            return false;
        }
        let Some(rrig) = self.replay_rig.as_ref() else {
            return false;
        };
        if rrig.scrub_dragging {
            let overlay = build_replay_theater_overlay_localized(rrig, Some(&self.menu));
            if let Some(frac) = replay_theater_scrub_fraction((self.width, self.height), mx, &overlay)
            {
                let target_t = frac * rrig.player.duration_s().max(0.0);
                self.seek_replay_to(target_t);
                if let Some(rrig_mut) = self.replay_rig.as_mut() {
                    rrig_mut.theater_hovered = Some(ReplayTheaterHit::TimelineScrub(frac));
                }
            }
            return true;
        }
        if self.mouse_dragging {
            if let Some(rrig_mut) = self.replay_rig.as_mut() {
                rrig_mut.theater_hovered = None;
            }
            return false;
        }
        let sw = self.width.max(1) as f32;
        let sh = self.height.max(1) as f32;
        let ui_scale = (sw / 1280.0).min(sh / 720.0).clamp(0.50, 2.25);
        let menu_ref = &self.menu;
        if let Some(rrig_mut) = self.replay_rig.as_mut() {
            if rrig_mut.clean_video {
                rrig_mut.show_restore_pill = my.is_finite() && my >= sh - 64.0 * ui_scale;
            } else {
                rrig_mut.show_restore_pill = false;
            }
            let overlay = build_replay_theater_overlay_localized(rrig_mut, Some(menu_ref));
            rrig_mut.theater_hovered =
                replay_theater_hit_test((self.width, self.height), (mx, my), &overlay);
        }
        false
    }

    fn handle_replay_mouse_release_headless(&mut self) {
        if let Some(rrig) = self.replay_rig.as_mut()
            && rrig.scrub_dragging
        {
            rrig.scrub_dragging = false;
            rrig.player.paused = rrig.scrub_was_paused;
        }
    }

    fn handle_window_focus_headless(&mut self, focused: bool) {
        self.window_focused = focused;
        self.input_mgr.set_window_focused(focused);
        if !focused {
            self.keys_down.clear();
            self.mouse_dragging = false;
            self.last_cursor = None;
            self.reset_turntable_drag();
            self.reset_replay_scrub_drag();
            if let Some(ed) = self.pacenote_editor.as_mut() {
                ed.hovered = None;
                ed.wheel_accum = 0.0;
            }
            self.input_mgr.stop_ffb();
        }
    }

    fn clear_turntable_preview(&mut self) {
        self.reset_turntable_drag();
        self.turntable_loader.cancel_and_clear();
        if let Some(renderer) = self.renderer.as_mut()
            && renderer.has_turntable_car()
        {
            renderer.clear_turntable_car();
        }
        self.menu.preview_loading = false;
        self.menu.preview_has_model = false;
        self.menu.preview_error = None;
        self.menu.hovered_car_preview = false;
    }

    fn update_turntable_preview(&mut self) {
        let Some(renderer) = self.renderer.as_mut() else {
            return;
        };
        // Keep loader's `loaded_key` synchronized if `Renderer` was rebuilt (e.g. after stage load).
        if self.turntable_loader.loaded_key.as_ref() != renderer.turntable_car_key() {
            self.turntable_loader.loaded_key = renderer.turntable_car_key().cloned();
        }
        let desired = self.menu.desired_turntable_car().map(|(k, _)| k);
        let now = Instant::now();
        if let Some((key, car_scene)) = self.turntable_loader.sync_and_poll(
            &self.cli.game_root,
            desired,
            &self.asset_cache,
            now,
        ) {
            renderer.set_turntable_car(key, &car_scene, (Vec3::ZERO, Vec3::ZERO));
        }

        let (camber, front_ride, rear_ride) = self.menu.garage_turntable_stance();
        renderer.set_turntable_pose(TurntablePose {
            yaw_rad: self.turntable_orbit.yaw_rad,
            pitch_rad: self.turntable_orbit.pitch_rad,
            zoom_factor: self.turntable_orbit.zoom_factor,
            headlights: self.menu.preview_headlights,
            front_camber_rad: camber,
            front_ride_delta_m: front_ride,
            rear_ride_delta_m: rear_ride,
            front_steer_rad: 0.14,
        });

        self.menu.preview_loading = self.turntable_loader.is_loading();
        self.menu.preview_has_model = renderer.has_turntable_car();
        self.menu.preview_error = self.turntable_loader.last_error.clone();
    }

    fn set_window_title(&mut self, title: String) {
        if let Some(w) = &self.window {
            w.set_title(&title);
        }
        self.last_window_title = title;
        self.last_title_update = Instant::now();
    }

    /// Applies a FreeFly mouse-drag physical pixel delta scaled by `1.0 / scale_factor` so drag
    /// sensitivity matches across 1x and 2x HiDPI/Retina displays.
    fn apply_free_cam_drag_delta(&mut self, dx_phys: f64, dy_phys: f64, scale_factor: f64) {
        let inv_scale = if scale_factor.is_finite() && scale_factor > 0.0 {
            (1.0 / scale_factor) as f32
        } else {
            1.0
        };
        let dx = dx_phys as f32 * inv_scale;
        let dy = dy_phys as f32 * inv_scale;
        self.camera.up = Vec3::Y;
        self.camera.near_plane = rbr_render::NEAR_PLANE;
        self.camera.yaw += dx * 0.004;
        self.camera.pitch = (self.camera.pitch - dy * 0.004).clamp(-1.45, 1.45);
    }

    /// Handles a mouse-wheel scroll delta while the launcher menu is open; returns `true` if the
    /// active menu list selection changed (zooms 3D car turntable when cursor is over `CarPreview`).
    fn handle_mouse_wheel_headless(&mut self, delta: MouseScrollDelta, scale_factor: f64) -> bool {
        if !self.menu.open {
            self.menu_wheel_accum = 0.0;
            return false;
        }
        let overlay = self.menu.to_overlay_state();
        if menu_hit_test((self.width, self.height), self.mouse_pos, &overlay) == MenuHit::CarPreview
        {
            let sf = if scale_factor.is_finite() && scale_factor > 0.0 {
                scale_factor as f32
            } else {
                1.0
            };
            let scroll_units = match delta {
                MouseScrollDelta::LineDelta(_x, y) => {
                    if y.is_finite() {
                        y.clamp(-5.0, 5.0)
                    } else {
                        0.0
                    }
                }
                MouseScrollDelta::PixelDelta(pos) => {
                    let py = pos.y as f32;
                    if py.is_finite() {
                        (py / (240.0 * sf)).clamp(-2.5, 2.5)
                    } else {
                        0.0
                    }
                }
            };
            self.turntable_orbit.apply_zoom_units(scroll_units);
            self.menu_wheel_accum = 0.0;
            return false;
        }
        let rows: isize = match delta {
            MouseScrollDelta::LineDelta(_x, y) => {
                self.menu_wheel_accum = 0.0;
                if !y.is_finite() || y.abs() < 1e-4 {
                    0
                } else {
                    // Positive `y` scrolls up (toward index 0); negative `y` scrolls down.
                    let mag = y.abs().round().clamp(1.0, 5.0) as isize;
                    if y > 0.0 { -mag } else { mag }
                }
            }
            MouseScrollDelta::PixelDelta(pos) => {
                let py = pos.y as f32;
                if !py.is_finite() || py.abs() < 1e-4 {
                    0
                } else {
                    let sf = if scale_factor.is_finite() && scale_factor > 0.0 {
                        scale_factor as f32
                    } else {
                        1.0
                    };
                    let step_px = 24.0 * sf;
                    if (self.menu_wheel_accum > 0.0 && py < 0.0)
                        || (self.menu_wheel_accum < 0.0 && py > 0.0)
                    {
                        self.menu_wheel_accum = 0.0;
                    }
                    self.menu_wheel_accum += py;
                    let ticks = (self.menu_wheel_accum / step_px).trunc() as isize;
                    self.menu_wheel_accum -= ticks as f32 * step_px;
                    (-ticks).clamp(-5, 5)
                }
            }
        };
        if rows == 0 {
            return false;
        }
        let changed = self.menu.handle_mouse_wheel(rows);
        if changed {
            self.play_ui_sfx(if rows < 0 {
                UiSfxKind::CursorUp
            } else {
                UiSfxKind::CursorDown
            });
        }
        changed
    }

    fn open_pacenote_editor(&mut self) -> bool {
        if self.rig.is_none() {
            return false;
        }
        self.pause_menu_open = false;
        self.pause_menu_hovered = None;
        self.input_mgr.stop_ffb();
        self.keys_down.clear();
        self.reset_mouse_drag();
        self.reset_replay_scrub_drag();

        let Some(rig) = self.rig.as_ref() else {
            return false;
        };

        let car_dist = rig.session.projection.distance_m;
        let notes = rig.session.pacenotes.notes();
        let selected_row = nearest_pacenote_row(notes, car_dist);
        let category_idx = notes
            .get(selected_row)
            .map_or(0, |n| editor_category_index_for_note(rig.session.pacenotes.catalog(), n.note_id));
        let has_saved_override =
            StagePaceNoteOverrides::override_path(&self.cli.saves_dir, &rig.stage_spec).is_file();
        let dirty = !has_saved_override && rig.session.pacenotes.is_modified_from_default();

        self.pacenote_editor = Some(PaceNoteEditorSession {
            selected_row,
            category_idx,
            dirty,
            has_saved_override,
            confirm_reset: false,
            status_message: None,
            status_tone: MenuTone::Normal,
            hovered: None,
            wheel_accum: 0.0,
        });
        true
    }

    fn close_pacenote_editor(&mut self) {
        if self.pacenote_editor.take().is_some() {
            if let Some(rig) = self.rig.as_mut()
                && let Some(audio) = rig.audio.as_mut()
            {
                audio.clear_codriver_preview();
            }
            self.keys_down.clear();
            self.input_mgr.reset_steering_state();
            self.last_frame = Instant::now();
        }
    }

    fn build_pacenote_editor_overlay(&self) -> Option<PaceNoteEditorOverlay> {
        let session = self.pacenote_editor.as_ref()?;
        let rig = self.rig.as_ref()?;
        let car_dist = rig.session.projection.distance_m;
        let sched = &rig.session.pacenotes;
        let catalog = sched.catalog();

        let mut rows = Vec::with_capacity(sched.note_count());
        for i in 0..sched.note_count() {
            let Some(pn) = sched.format_editor_note_at(i, car_dist) else {
                continue;
            };
            let severity = match pn.severity {
                NoteSeverity::HairpinOrTight => HudNoteSeverity::HairpinOrTight,
                NoteSeverity::Medium => HudNoteSeverity::Medium,
                NoteSeverity::Fast => HudNoteSeverity::Fast,
                NoteSeverity::Hazard => HudNoteSeverity::Hazard,
                NoteSeverity::Info => HudNoteSeverity::Info,
            };
            let direction = match pn.direction {
                NoteDirection::Left => HudNoteDirection::Left,
                NoteDirection::Right => HudNoteDirection::Right,
                NoteDirection::Straight => HudNoteDirection::Straight,
                NoteDirection::None => HudNoteDirection::None,
            };
            let icon = HudPacenoteIcon::infer(
                Some(pn.note_id),
                &pn.short_code,
                &pn.label,
                severity,
                direction,
            );
            let modifiers = HudPacenoteModifiers::from_dls_flags(pn.flags);
            let next_link = pn.next_link.map(|l| match l {
                PaceNoteLink::Into => HudPacenoteLink::Into,
                PaceNoteLink::Onto => HudPacenoteLink::Onto,
                PaceNoteLink::And => HudPacenoteLink::And,
            });
            rows.push(PaceNoteEditorRow {
                note_index: i,
                note_id: pn.note_id,
                distance_m: pn.note_distance_m,
                delta_from_car_m: pn.note_distance_m - car_dist,
                short_code: pn.short_code,
                label: pn.label,
                severity,
                direction,
                icon,
                modifiers,
                no_link: (pn.flags & pacenote_flags::NO_LINK) != 0,
                next_link,
                next_gap_m: pn.next_gap_m,
            });
        }

        let selected_row = session.selected_row.min(rows.len().saturating_sub(1));
        let (category_label, palette) = editor_palette_for_category(catalog, session.category_idx);
        let call_position_text = if let Some(sel) = rows.get(selected_row) {
            if let Some(pos) = palette.iter().position(|&id| id == sel.note_id) {
                format!("{}/{}", pos + 1, palette.len())
            } else {
                format!("-/{}", palette.len())
            }
        } else {
            format!("0/{}", palette.len())
        };
        let voice_short = catalog
            .active_voice_pack
            .split('/')
            .filter(|seg| !seg.eq_ignore_ascii_case("male") && !seg.eq_ignore_ascii_case("female"))
            .map(str::to_ascii_uppercase)
            .collect::<Vec<_>>()
            .join(" / ");
        let voice_label = format!(
            "{} | {}",
            if voice_short.is_empty() {
                "CO-DRIVER".to_string()
            } else {
                voice_short
            },
            catalog.active_style.to_ascii_uppercase()
        );

        Some(PaceNoteEditorOverlay {
            stage_name: rig.session.stage_name.clone(),
            voice_label,
            car_distance_m: car_dist,
            stage_length_m: rig.session.stage_length_m(),
            rows,
            selected_row,
            category_label,
            call_position_text,
            dirty: session.dirty,
            has_saved_override: session.has_saved_override,
            confirm_reset: session.confirm_reset,
            audio_muted: rig.audio_muted,
            status_message: session.status_message.clone(),
            status_tone: session.status_tone,
            hovered: session.hovered,
            labels: self.menu.build_pacenote_editor_labels(),
        })
    }

    fn apply_pacenote_editor_hit(&mut self, hit: PaceNoteEditorHit) {
        if hit == PaceNoteEditorHit::Close {
            self.play_ui_sfx(UiSfxKind::Back);
            self.close_pacenote_editor();
            return;
        }
        let Some(rig) = self.rig.as_mut() else {
            self.pacenote_editor = None;
            return;
        };
        let Some(ed) = self.pacenote_editor.as_mut() else {
            return;
        };
        let car_dist = rig.session.projection.distance_m.max(0.0);
        let stage_max_m = rig
            .session
            .markers
            .finish_m
            .max(rig.session.driveline.total_length_m())
            .max(car_dist + 100.0);
        let note_count = rig.session.pacenotes.note_count();
        if note_count > 0 {
            ed.selected_row = ed.selected_row.min(note_count - 1);
        } else {
            ed.selected_row = 0;
        }

        if hit != PaceNoteEditorHit::ResetDefault {
            ed.confirm_reset = false;
        }

        let mut sfx: Option<UiSfxKind> = None;
        match hit {
            PaceNoteEditorHit::Close => unreachable!(),
            PaceNoteEditorHit::JumpToCar => {
                if note_count > 0 {
                    ed.selected_row = nearest_pacenote_row(rig.session.pacenotes.notes(), car_dist);
                    if let Some(n) = rig.session.pacenotes.notes().get(ed.selected_row) {
                        ed.category_idx =
                            editor_category_index_for_note(rig.session.pacenotes.catalog(), n.note_id);
                    }
                    sfx = Some(UiSfxKind::CursorUp);
                }
            }
            PaceNoteEditorHit::ListScrollUp => {
                if ed.selected_row > 0 {
                    ed.selected_row -= 1;
                    sfx = Some(UiSfxKind::CursorUp);
                }
            }
            PaceNoteEditorHit::ListScrollDown => {
                if ed.selected_row + 1 < note_count {
                    ed.selected_row += 1;
                    sfx = Some(UiSfxKind::CursorDown);
                }
            }
            PaceNoteEditorHit::SelectRow(idx) => {
                if idx < note_count {
                    ed.selected_row = idx;
                    if let Some(n) = rig.session.pacenotes.notes().get(idx) {
                        ed.category_idx =
                            editor_category_index_for_note(rig.session.pacenotes.catalog(), n.note_id);
                    }
                    sfx = Some(UiSfxKind::CursorUp);
                }
            }
            PaceNoteEditorHit::Audition => {
                if let Some(trig) = rig
                    .session
                    .pacenotes
                    .preview_trigger_for_index(ed.selected_row, car_dist)
                {
                    if rig.audio_muted {
                        ed.status_message = Some("AUDIO MUTED".to_string());
                        ed.status_tone = MenuTone::Warning;
                    } else if let Some(audio) = rig.audio.as_mut() {
                        let queued = audio.audition_codriver_clips(&trig.voice_clips);
                        if queued > 0 {
                            ed.status_message = Some(format!("PLAYING: {}", trig.hud_note.label));
                            ed.status_tone = MenuTone::Accent;
                        } else {
                            ed.status_message = Some("NO VOICE CLIP FOR NOTE".to_string());
                            ed.status_tone = MenuTone::Warning;
                        }
                    } else {
                        ed.status_message = Some(format!("PREVIEW: {}", trig.hud_note.label));
                        ed.status_tone = MenuTone::Accent;
                    }
                }
            }
            PaceNoteEditorHit::PrevCategory | PaceNoteEditorHit::NextCategory => {
                let total_cats = rig.session.pacenotes.catalog().categories().len() + 1;
                if total_cats > 0 {
                    ed.category_idx = if hit == PaceNoteEditorHit::PrevCategory {
                        (ed.category_idx + total_cats - 1) % total_cats
                    } else {
                        (ed.category_idx + 1) % total_cats
                    };
                    sfx = Some(UiSfxKind::CursorUp);
                }
            }
            PaceNoteEditorHit::PrevCall | PaceNoteEditorHit::NextCall => {
                if let Some(&cur) = rig.session.pacenotes.notes().get(ed.selected_row) {
                    let (_, palette) =
                        editor_palette_for_category(rig.session.pacenotes.catalog(), ed.category_idx);
                    if !palette.is_empty() {
                        let next_id = if let Some(pos) = palette.iter().position(|&id| id == cur.note_id)
                        {
                            let next_pos = if hit == PaceNoteEditorHit::PrevCall {
                                (pos + palette.len() - 1) % palette.len()
                            } else {
                                (pos + 1) % palette.len()
                            };
                            palette[next_pos]
                        } else {
                            palette[0]
                        };
                        let updated = DlsCalloutNote {
                            note_id: next_id,
                            ..cur
                        };
                        if let Some(new_idx) =
                            rig.session.pacenotes.update_note(ed.selected_row, updated, car_dist)
                        {
                            ed.selected_row = new_idx;
                            ed.dirty = true;
                            if let Some(h) =
                                rig.session.pacenotes.format_editor_note_at(new_idx, car_dist)
                            {
                                ed.status_message = Some(format!("SET: {}", h.label));
                                ed.status_tone = MenuTone::Accent;
                            }
                            sfx = Some(UiSfxKind::CursorUp);
                        }
                    }
                }
            }
            PaceNoteEditorHit::NudgeDistance(delta_m) => {
                if let Some(&cur) = rig.session.pacenotes.notes().get(ed.selected_row) {
                    let new_dist = (cur.distance_m + delta_m as f32).clamp(0.0, stage_max_m);
                    let updated = DlsCalloutNote {
                        distance_m: new_dist,
                        ..cur
                    };
                    if let Some(new_idx) =
                        rig.session.pacenotes.update_note(ed.selected_row, updated, car_dist)
                    {
                        ed.selected_row = new_idx;
                        ed.dirty = true;
                        ed.status_message = Some(format!("MOVED TO {:.1}M", new_dist));
                        ed.status_tone = MenuTone::Accent;
                        sfx = Some(UiSfxKind::CursorUp);
                    }
                }
            }
            PaceNoteEditorHit::SnapToCar => {
                if let Some(&cur) = rig.session.pacenotes.notes().get(ed.selected_row) {
                    let updated = DlsCalloutNote {
                        distance_m: car_dist,
                        ..cur
                    };
                    if let Some(new_idx) =
                        rig.session.pacenotes.update_note(ed.selected_row, updated, car_dist)
                    {
                        ed.selected_row = new_idx;
                        ed.dirty = true;
                        ed.status_message = Some(format!("SNAPPED TO CAR @ {:.1}M", car_dist));
                        ed.status_tone = MenuTone::Accent;
                        sfx = Some(UiSfxKind::Confirm);
                    }
                }
            }
            PaceNoteEditorHit::ToggleModifier(m) => {
                if let Some(&cur) = rig.session.pacenotes.notes().get(ed.selected_row) {
                    let updated = DlsCalloutNote {
                        flags: pacenote_flags::toggle_modifier(cur.flags, m.flag_bit()),
                        ..cur
                    };
                    if let Some(new_idx) =
                        rig.session.pacenotes.update_note(ed.selected_row, updated, car_dist)
                    {
                        ed.selected_row = new_idx;
                        ed.dirty = true;
                        sfx = Some(UiSfxKind::Confirm);
                    }
                }
            }
            PaceNoteEditorHit::ToggleNoLink => {
                if let Some(&cur) = rig.session.pacenotes.notes().get(ed.selected_row) {
                    let updated = DlsCalloutNote {
                        flags: pacenote_flags::toggle_modifier(cur.flags, pacenote_flags::NO_LINK),
                        ..cur
                    };
                    if let Some(new_idx) =
                        rig.session.pacenotes.update_note(ed.selected_row, updated, car_dist)
                    {
                        ed.selected_row = new_idx;
                        ed.dirty = true;
                        let is_off = (updated.flags & pacenote_flags::NO_LINK) != 0;
                        ed.status_message = Some(if is_off {
                            "LINK SUPPRESSED (NO LINK)".to_string()
                        } else {
                            "AUTO LINK ENABLED".to_string()
                        });
                        ed.status_tone = MenuTone::Accent;
                        sfx = Some(UiSfxKind::Confirm);
                    }
                }
            }
            PaceNoteEditorHit::AddAtCar => {
                let (_, palette) =
                    editor_palette_for_category(rig.session.pacenotes.catalog(), ed.category_idx);
                let default_id = if ed.category_idx == 0 {
                    8 // RIGHT 4
                } else {
                    palette.first().copied().unwrap_or(8)
                };
                let inserted = rig.session.pacenotes.insert_note(
                    DlsCalloutNote {
                        note_id: default_id,
                        flags: 0,
                        distance_m: car_dist,
                    },
                    car_dist,
                );
                ed.selected_row = inserted;
                ed.dirty = true;
                ed.status_message = Some(format!("ADDED NOTE @ {:.0}M", car_dist));
                ed.status_tone = MenuTone::Good;
                sfx = Some(UiSfxKind::Confirm);
            }
            PaceNoteEditorHit::DeleteSelected => {
                if rig
                    .session
                    .pacenotes
                    .remove_note(ed.selected_row, car_dist)
                    .is_some()
                {
                    let new_len = rig.session.pacenotes.note_count();
                    ed.selected_row = ed.selected_row.min(new_len.saturating_sub(1));
                    ed.dirty = true;
                    ed.status_message = Some(format!("DELETED NOTE ({new_len} REMAINING)"));
                    ed.status_tone = MenuTone::Warning;
                    sfx = Some(UiSfxKind::Back);
                }
            }
            PaceNoteEditorHit::SaveOverrides => {
                let ov = StagePaceNoteOverrides {
                    stage_spec: rig.stage_spec.clone(),
                    style: Some(rig.session.pacenotes.catalog().active_style.clone()),
                    notes: rig.session.pacenotes.notes().to_vec(),
                };
                match ov.save_for_stage(&self.cli.saves_dir, rig.session.pacenotes.catalog()) {
                    Ok(_) => {
                        ed.dirty = false;
                        ed.has_saved_override = true;
                        ed.status_message = Some(format!("SAVED OVERRIDES ({} NOTES)", ov.notes.len()));
                        ed.status_tone = MenuTone::Good;
                        sfx = Some(UiSfxKind::Confirm);
                    }
                    Err(e) => {
                        ed.status_message = Some(format!("SAVE FAILED: {e}"));
                        ed.status_tone = MenuTone::Danger;
                        sfx = Some(UiSfxKind::Error);
                    }
                }
            }
            PaceNoteEditorHit::ResetDefault => {
                if !ed.confirm_reset {
                    ed.confirm_reset = true;
                    ed.status_message = Some("CLICK AGAIN TO RESET TO STAGE DEFAULT".to_string());
                    ed.status_tone = MenuTone::Warning;
                    sfx = Some(UiSfxKind::CursorDown);
                } else {
                    rig.session.pacenotes.reset_to_defaults(car_dist);
                    let _ = StagePaceNoteOverrides::delete_for_stage(
                        &self.cli.saves_dir,
                        &rig.stage_spec,
                    );
                    ed.dirty = false;
                    ed.has_saved_override = false;
                    ed.confirm_reset = false;
                    ed.selected_row = nearest_pacenote_row(rig.session.pacenotes.notes(), car_dist);
                    ed.status_message = Some("RESET TO STAGE DEFAULT".to_string());
                    ed.status_tone = MenuTone::Good;
                    sfx = Some(UiSfxKind::Confirm);
                }
            }
        }
        if let Some(kind) = sfx {
            self.play_ui_sfx(kind);
        }
    }

    fn handle_pacenote_editor_key_headless(&mut self, code: KeyCode, repeat: bool) {
        if matches!(code, KeyCode::ShiftLeft | KeyCode::ShiftRight) {
            self.keys_down.insert(code);
            return;
        }
        let shift_held = self.keys_down.contains(&KeyCode::ShiftLeft)
            || self.keys_down.contains(&KeyCode::ShiftRight);
        if repeat
            && matches!(
                code,
                KeyCode::Escape
                    | KeyCode::KeyO
                    | KeyCode::Space
                    | KeyCode::Enter
                    | KeyCode::KeyA
                    | KeyCode::Insert
                    | KeyCode::Delete
                    | KeyCode::Backspace
                    | KeyCode::KeyL
                    | KeyCode::KeyS
                    | KeyCode::KeyC
            )
        {
            return;
        }
        match code {
            KeyCode::Escape | KeyCode::KeyO => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::Close);
            }
            KeyCode::ArrowUp => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::ListScrollUp);
            }
            KeyCode::ArrowDown => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::ListScrollDown);
            }
            KeyCode::PageUp => {
                for _ in 0..5 {
                    self.apply_pacenote_editor_hit(PaceNoteEditorHit::ListScrollUp);
                }
            }
            KeyCode::PageDown => {
                for _ in 0..5 {
                    self.apply_pacenote_editor_hit(PaceNoteEditorHit::ListScrollDown);
                }
            }
            KeyCode::Home | KeyCode::KeyJ => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::JumpToCar);
            }
            KeyCode::ArrowLeft => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::PrevCall);
            }
            KeyCode::ArrowRight => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::NextCall);
            }
            KeyCode::BracketLeft => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::PrevCategory);
            }
            KeyCode::BracketRight => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::NextCategory);
            }
            KeyCode::Minus | KeyCode::NumpadSubtract => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::NudgeDistance(if shift_held {
                    -10
                } else {
                    -1
                }));
            }
            KeyCode::Equal | KeyCode::NumpadAdd => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::NudgeDistance(if shift_held {
                    10
                } else {
                    1
                }));
            }
            KeyCode::KeyC => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::SnapToCar);
            }
            KeyCode::Space | KeyCode::Enter => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::Audition);
            }
            KeyCode::KeyA | KeyCode::Insert => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::AddAtCar);
            }
            KeyCode::Delete | KeyCode::Backspace => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::DeleteSelected);
            }
            KeyCode::KeyL => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::ToggleNoLink);
            }
            KeyCode::KeyS => {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::SaveOverrides);
            }
            _ => {}
        }
    }

    fn handle_pacenote_editor_mouse_press_headless(&mut self, mx: f32, my: f32) -> bool {
        let Some(overlay) = self.build_pacenote_editor_overlay() else {
            return false;
        };
        if let Some(hit) = pacenote_editor_hit_test((self.width, self.height), (mx, my), &overlay) {
            self.apply_pacenote_editor_hit(hit);
        }
        // Modal editor consumes all clicks while open so FreeFly camera drag never activates.
        true
    }

    fn handle_pacenote_editor_mouse_move_headless(&mut self, mx: f32, my: f32) -> bool {
        let Some(overlay) = self.build_pacenote_editor_overlay() else {
            return false;
        };
        let hit = pacenote_editor_hit_test((self.width, self.height), (mx, my), &overlay);
        if let Some(ed) = self.pacenote_editor.as_mut() {
            ed.hovered = hit;
        }
        true
    }

    fn handle_pacenote_editor_mouse_wheel_headless(
        &mut self,
        delta: MouseScrollDelta,
        scale_factor: f64,
    ) -> bool {
        if self.pacenote_editor.is_none() {
            return false;
        }
        let sf = if scale_factor.is_finite() && scale_factor > 0.0 {
            scale_factor as f32
        } else {
            1.0
        };
        let step_delta = match delta {
            MouseScrollDelta::LineDelta(_, y) => -y,
            MouseScrollDelta::PixelDelta(pos) => -(pos.y as f32) / (32.0 * sf),
        };
        if !step_delta.is_finite() {
            return true;
        }
        let mut steps = 0i32;
        if let Some(ed) = self.pacenote_editor.as_mut() {
            ed.wheel_accum += step_delta;
            while ed.wheel_accum >= 1.0 {
                ed.wheel_accum -= 1.0;
                steps += 1;
            }
            while ed.wheel_accum <= -1.0 {
                ed.wheel_accum += 1.0;
                steps -= 1;
            }
        }
        if steps > 0 {
            for _ in 0..steps.min(12) {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::ListScrollDown);
            }
        } else if steps < 0 {
            for _ in 0..(-steps).min(12) {
                self.apply_pacenote_editor_hit(PaceNoteEditorHit::ListScrollUp);
            }
        }
        true
    }

    fn build_stage_results_overlay(&self) -> Option<PostStageResultsOverlay> {
        if self.stage_results_dismissed || self.pause_menu_open || self.pacenote_editor.is_some() {
            return None;
        }
        let rig = self.rig.as_ref()?;
        if let StagePhase::Finished(res) = &rig.session.phase {
            Some(self.menu.build_post_stage_results(
                res,
                &rig.stage_spec,
                &rig.session.stage_name,
                Some(&rig.launching_profile_name),
            ))
        } else {
            None
        }
    }

    fn activate_pause_menu_choice(&mut self, idx: usize, event_loop: &ActiveEventLoop) {
        if self.activate_pause_menu_choice_headless(idx) {
            event_loop.exit();
        }
    }

    fn activate_pause_menu_choice_headless(&mut self, idx: usize) -> bool {
        match idx {
            PAUSE_IDX_RESUME => {
                // Resume Stage
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.close_pacenote_editor();
                self.keys_down.clear();
                self.input_mgr.reset_steering_state();
                self.last_frame = Instant::now();
            }
            PAUSE_IDX_RESTART => {
                // Restart Stage
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.trigger_full_restart();
                self.keys_down.clear();
                self.last_frame = Instant::now();
            }
            PAUSE_IDX_CFH => {
                // Call for Help (dynamic retail +10s/+20s/+35s)
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.close_pacenote_editor();
                self.trigger_call_for_help();
                self.keys_down.clear();
                self.last_frame = Instant::now();
            }
            PAUSE_IDX_PACENOTE_EDITOR => {
                // In-Game Pacenote Editor (`[O]`)
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.open_pacenote_editor();
            }
            PAUSE_IDX_PRACTICE_START => {
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.close_pacenote_editor();
                self.trigger_sector_jump(PracticeSector::Start);
                self.keys_down.clear();
                self.last_frame = Instant::now();
            }
            PAUSE_IDX_PRACTICE_SPLIT1 => {
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.close_pacenote_editor();
                self.trigger_sector_jump(PracticeSector::Split1);
                self.keys_down.clear();
                self.last_frame = Instant::now();
            }
            PAUSE_IDX_PRACTICE_SPLIT2 => {
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.close_pacenote_editor();
                self.trigger_sector_jump(PracticeSector::Split2);
                self.keys_down.clear();
                self.last_frame = Instant::now();
            }
            PAUSE_IDX_CONTROLS => {
                // Controls & Keybindings
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.close_pacenote_editor();
                self.input_mgr.stop_ffb();
                self.reset_mouse_drag();
                self.menu.active_tab = MenuTab::Controls;
                self.menu.hovered_row = None;
                self.menu.open = true;
                self.keys_down.clear();
            }
            PAUSE_IDX_LAUNCHER => {
                // Stage & Car Launcher
                self.pause_menu_open = false;
                self.pause_menu_hovered = None;
                self.close_pacenote_editor();
                self.input_mgr.stop_ffb();
                self.reset_mouse_drag();
                self.menu.active_tab = MenuTab::SingleStage;
                self.menu.hovered_row = None;
                self.menu.open = true;
                self.keys_down.clear();
            }
            PAUSE_IDX_EXIT => {
                // Retire / Exit
                self.close_pacenote_editor();
                self.input_mgr.stop_ffb();
                return true;
            }
            _ => {}
        }
        false
    }

    fn reset_school_tracker_if_active(&mut self) {
        let dls_opt = self.rig.as_ref().and_then(|rig| {
            let stage_base = resolve_stage_base(&self.cli.game_root, &rig.stage_spec);
            fs::read(stage_base.with_extension("dls"))
                .ok()
                .and_then(|b| DlsFile::parse(&b).ok())
        });
        self.school_tracker = match self.menu.active_run_mode {
            ActiveRunMode::RallySchool { lesson_idx } => self
                .menu
                .school
                .lessons
                .get(lesson_idx)
                .map(|lesson| SchoolTriggerSession::for_lesson_with_dls(lesson, dls_opt.as_ref())),
            _ => None,
        };
    }

    fn restore_menu_audio_if_idle(&mut self) {
        if self.rig.is_none()
            && self.replay_rig.is_none()
            && !self.cli.no_audio
            && self.menu_audio.is_none()
        {
            let headless = self.cli.screenshot.is_some() || cfg!(test);
            let mut eng = AudioEngine::new(&self.cli.game_root, "frontend", headless);
            eng.set_vehicle_paused(true);
            eng.set_music_mode(if self.menu.in_service_park() {
                MusicMode::ServicePark
            } else {
                MusicMode::Frontend
            });
            self.menu_audio = Some(eng);
        }
    }

    fn reload_gpu_scene(&mut self, new_scene: SceneData) {
        self.clear_turntable_preview();
        self.scene = new_scene;
        if self.renderer.is_some() {
            let target_color_format = self.surface_config.as_ref().map(|cfg| cfg.format);
            let needs_rebuild = self.renderer.as_ref().is_some_and(|r| {
                target_color_format.is_some_and(|fmt| r.config().color_format != fmt)
            });
            if !needs_rebuild {
                if let Some(renderer) = self.renderer.as_mut() {
                    renderer.reload_scene(&self.scene);
                }
            } else if let Some(old) = self.renderer.as_ref() {
                let device = old.device().clone();
                let queue = old.queue().clone();
                let supports_bc = old.supports_bc();
                let adapter_name = old.adapter_name().to_string();
                let mut cfg = old.config();
                if let Some(fmt) = target_color_format {
                    cfg.color_format = fmt;
                }
                // Release old stage/car GPU textures & vertex buffers before allocating the new scene
                // so switching stages/cars does not double peak VRAM.
                self.renderer = None;
                match Renderer::from_device(
                    device,
                    queue,
                    supports_bc,
                    adapter_name,
                    cfg,
                    &self.scene,
                ) {
                    Ok(new_r) => {
                        self.renderer = Some(new_r);
                    }
                    Err(err) => {
                        eprintln!("Error reloading GPU scene: {err}");
                    }
                }
            }
            if let Some(mut renderer) = self.renderer.take() {
                renderer.set_ui_locale(self.menu.build_ui_locale_labels());
                let pause = self.build_pause_overlay();
                let results = self.build_stage_results_overlay();
                let prompt = self
                    .school_tracker
                    .as_ref()
                    .map(SchoolTriggerSession::hud_objective_prompt);
                if let Some(rig) = &self.rig {
                    sync_renderer_to_sim_localized(
                        &mut renderer,
                        rig,
                        pause,
                        results,
                        prompt,
                        self.input_mgr.bindings(),
                        Some(&self.menu),
                    );
                }
                self.renderer = Some(renderer);
                // Free duplicate CPU scene vertex/index/texture buffers after GPU upload succeeds
                // while retaining lightweight `car_ini`, `car_ground_offset_y`, `start_pose`, and `game_root`.
                self.scene.release_uploaded_buffers();
            }
        }
        // Reset frame timestamp after blocking disk/physics/GPU scene reload so frame 1 does not
        // absorb load latency as a huge `dt` jump.
        self.last_frame = Instant::now();
    }

    fn resolve_stage_loading_meta(&self, stage_spec: &str, condition: &str) -> (String, String) {
        let cond_up = condition.to_ascii_uppercase();
        if let Some(st) = self
            .menu
            .catalog
            .stages
            .iter()
            .find(|s| s.spec.eq_ignore_ascii_case(stage_spec))
        {
            let cond = if st.length_km > 0.05 {
                format!(
                    "{}  |  {}  |  {:.1} KM",
                    st.surface_hint.to_ascii_uppercase(),
                    cond_up,
                    st.length_km
                )
            } else {
                format!("{}  |  {}", st.surface_hint.to_ascii_uppercase(), cond_up)
            };
            (st.display_name.to_ascii_uppercase(), cond)
        } else {
            (friendly_stage_display_name(stage_spec), cond_up)
        }
    }

    fn resolve_car_loading_name(&self, car_sgc: &str) -> String {
        let norm = normalize_car_spec(&self.cli.game_root, car_sgc);
        if let Some(car) = self
            .menu
            .catalog
            .cars
            .iter()
            .find(|c| c.sgc_rel_path.eq_ignore_ascii_case(&norm))
        {
            car.display_name.to_ascii_uppercase()
        } else {
            friendly_car_display_name(&norm)
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn spawn_async_load<F>(
        &mut self,
        mode_label: String,
        stage_name: String,
        car_name: String,
        condition_label: String,
        cancellable: bool,
        from_menu_launch: bool,
        is_drive_launch: bool,
        failure_prefix: &'static str,
        worker: F,
    ) where
        F: FnOnce(Arc<Mutex<LoadProgressShared>>, Arc<AtomicBool>) -> Result<AsyncLoadPayload, AsyncLoadError>
            + Send
            + 'static,
    {
        // Compile-time guarantee that `AsyncLoadPayload` and `AsyncLoadError` stay `Send`.
        fn assert_send<T: Send>() {}
        assert_send::<AsyncLoadPayload>();
        assert_send::<AsyncLoadError>();

        self.pause_menu_open = false;
        self.pause_menu_hovered = None;
        self.close_pacenote_editor();
        self.menu.open = false;
        self.clear_turntable_preview();
        self.reset_mouse_drag();
        self.keys_down.clear();
        self.input_mgr.stop_ffb();
        self.prev_cam_eye = None;

        let tip_text = pick_loading_tip(&format!("{stage_name}:{car_name}"));
        let progress = Arc::new(Mutex::new(LoadProgressShared {
            progress_01: 0.02,
            phase_label: "INITIALIZING STAGE LOADER...".to_string(),
        }));
        let cancel = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();
        let tx_bg = tx.clone();
        let prog_bg = Arc::clone(&progress);
        let cancel_bg = Arc::clone(&cancel);

        let spawn_res = std::thread::Builder::new()
            .name("rbr-async-loader".to_string())
            .spawn(move || {
                let res = worker(prog_bg, cancel_bg);
                let _ = tx_bg.send(res);
            });
        if spawn_res.is_err() {
            let _ = tx.send(Err(AsyncLoadError::Failed(
                "failed to spawn background loader thread".to_string(),
            )));
        }

        let load = ActiveAsyncLoad {
            mode_label,
            stage_name,
            car_name,
            condition_label,
            tip_text,
            started_at: Instant::now(),
            cancellable,
            from_menu_launch,
            is_drive_launch,
            failure_prefix,
            progress,
            cancel,
            stage: AsyncLoadStage::Running { rx },
        };
        if let Some(renderer) = self.renderer.as_mut() {
            renderer.set_menu(None);
            renderer.set_hud(None);
            renderer.set_loading(Some(load.to_overlay_state()));
        }
        self.active_load = Some(load);
    }

    fn start_startup_cli_async_load(&mut self) {
        let cli = self.cli.clone();
        let stage_spec = cli.stage.as_deref().unwrap_or("CAR SHOWROOM");
        let (stage_name, condition_label) = self.resolve_stage_loading_meta(stage_spec, &cli.condition);
        let car_name = cli
            .car
            .as_deref()
            .map(|c| self.resolve_car_loading_name(c))
            .unwrap_or_else(|| "FREE CAMERA".to_string());
        let voice_pack = self.menu.active_voice_pack_id();
        let pn_style = self.menu.active_pacenote_style();
        let pn_lead = self.menu.pacenote_lead_s;
        let profile_name = self.menu.active_profile_name().to_string();
        let ffb_settings = self.menu.ffb_settings;
        let asset_cache = Arc::clone(&self.asset_cache);
        let vfs_cache = self.vfs_cache.clone();

        self.spawn_async_load(
            "LOADING STAGE".to_string(),
            stage_name,
            car_name,
            condition_label,
            true,
            false,
            true,
            "LOAD FAILED",
            move |prog, cancel| {
                let mut report = |frac: f32, msg: &str| {
                    if let Ok(mut g) = prog.lock() {
                        g.update(frac, msg);
                    }
                };
                let (scene, mut rig) = build_scene_and_rig_prepared(
                    &cli,
                    Some((&voice_pack, &pn_style, pn_lead)),
                    &asset_cache,
                    Some(&vfs_cache),
                    &mut report,
                    Some(cancel.as_ref()),
                )?;
                if let Some(r) = rig.as_mut() {
                    r.launching_profile_name = profile_name;
                    r.sim.ffb_settings = ffb_settings;
                }
                Ok(AsyncLoadPayload::Drive {
                    scene: Box::new(scene),
                    rig: rig.map(Box::new),
                    from_menu_launch: false,
                })
            },
        );
    }

    fn start_replay_path_async_load(&mut self, replay_path: PathBuf, from_menu_launch: bool) {
        let mut rcli = if from_menu_launch {
            sanitize_cli_for_menu_launch(&self.cli)
        } else {
            self.cli.clone()
        };
        if from_menu_launch {
            rcli.tv_cam = true;
        }
        let stage_name = replay_path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("REPLAY")
            .replace('_', " ")
            .to_ascii_uppercase();
        let cond = rcli.condition.to_ascii_uppercase();
        let asset_cache = Arc::clone(&self.asset_cache);
        let vfs_cache = self.vfs_cache.clone();

        self.spawn_async_load(
            "REPLAY THEATER".to_string(),
            stage_name,
            "REPLAY PLAYBACK".to_string(),
            cond,
            true,
            from_menu_launch,
            false,
            "REPLAY FAILED",
            move |prog, cancel| {
                let mut report = |frac: f32, msg: &str| {
                    if let Ok(mut g) = prog.lock() {
                        g.update(frac, msg);
                    }
                };
                let (scene, replay_rig) = build_replay_scene_and_rig_prepared(
                    &rcli,
                    &replay_path,
                    &asset_cache,
                    Some(&vfs_cache),
                    &mut report,
                    Some(cancel.as_ref()),
                )?;
                let initial_title = format_replay_window_title(
                    &replay_rig,
                    replay_rig.player.sample_at(0.0).as_ref(),
                );
                Ok(AsyncLoadPayload::Replay {
                    scene: Box::new(scene),
                    replay_rig: Box::new(replay_rig),
                    initial_title,
                })
            },
        );
    }

    fn cancel_active_load(&mut self) -> bool {
        let Some(load) = self.active_load.as_ref() else {
            return false;
        };
        if !load.cancellable {
            return false;
        }
        let load = self.active_load.take().expect("checked Some");
        load.cancel.store(true, Ordering::Relaxed);
        if load.from_menu_launch && load.is_drive_launch {
            self.menu.cancel_pending_launch();
        }
        self.menu.open = true;
        self.menu.status_message = Some("LOAD CANCELLED".to_string());
        self.reset_mouse_drag();
        self.keys_down.clear();
        self.restore_menu_audio_if_idle();
        if let Some(renderer) = self.renderer.as_mut() {
            renderer.set_loading(None);
            renderer.set_hud(None);
            renderer.set_menu(Some(self.menu.to_overlay_state()));
        }
        self.last_frame = Instant::now();
        true
    }

    fn fail_active_load(
        &mut self,
        from_menu_launch: bool,
        is_drive_launch: bool,
        failure_prefix: &'static str,
        err: AsyncLoadError,
    ) {
        if let Some(renderer) = self.renderer.as_mut() {
            renderer.set_loading(None);
        }
        match err {
            AsyncLoadError::Cancelled => {
                if from_menu_launch && is_drive_launch {
                    self.menu.cancel_pending_launch();
                }
                self.menu.open = true;
                self.menu.status_message = Some("LOAD CANCELLED".to_string());
            }
            AsyncLoadError::Failed(msg) => {
                if from_menu_launch && is_drive_launch {
                    let _ = apply_launch_drive_outcome(
                        &mut self.menu,
                        &mut self.stage_results_dismissed,
                        Err::<(), _>(msg),
                    );
                } else {
                    self.menu.open = true;
                    self.menu.status_message = Some(format!("{failure_prefix}: {msg}"));
                }
            }
        }
        self.reset_mouse_drag();
        self.keys_down.clear();
        self.restore_menu_audio_if_idle();
        if let Some(renderer) = self.renderer.as_mut() {
            renderer.set_hud(None);
            renderer.set_menu(Some(self.menu.to_overlay_state()));
        }
        self.last_frame = Instant::now();
    }

    fn commit_loaded_payload(&mut self, payload: AsyncLoadPayload) {
        // Release frontend audio stream before opening the stage/replay AudioEngine stream.
        self.menu_audio = None;
        self.pause_menu_open = false;
        self.close_pacenote_editor();
        self.input_mgr.stop_ffb();
        self.prev_cam_eye = None;

        match payload {
            AsyncLoadPayload::Drive {
                scene,
                rig,
                from_menu_launch,
            } => {
                let scene = *scene;
                let mut new_rig = rig
                    .map(|r| r.map_audio(|spec| spec.map(DeferredStageAudioSpec::instantiate)));
                if from_menu_launch {
                    let committed_token = self.menu.commit_launched_drive();
                    self.stage_results_dismissed = false;
                    if let Some(r) = new_rig.as_mut() {
                        r.run_attempt_token = committed_token;
                        r.session
                            .set_outside_assistance_rule(outside_assistance_rule_for_menu(&self.menu));
                        r.session.set_fidelity_mode(self.menu.fidelity_mode);
                        r.virtual_mirror_enabled = self.menu.hud_config.show_virtual_mirror;
                    }
                } else {
                    self.stage_results_dismissed = false;
                    if let Some(r) = new_rig.as_mut() {
                        r.session.set_fidelity_mode(self.menu.fidelity_mode);
                        r.virtual_mirror_enabled = self.menu.hud_config.show_virtual_mirror;
                    }
                }
                let preset = if from_menu_launch {
                    CameraPreset::Chase
                } else {
                    self.cli.camera
                };
                self.camera = Camera::from_preset(preset, scene.start_pose);
                self.replay_rig = None;
                self.rig = new_rig;
                self.reset_school_tracker_if_active();
                self.reload_gpu_scene(scene);
                self.keys_down.clear();
                self.input_mgr.reset_steering_state();
                self.last_window_title.clear();
                self.pause_menu_hovered = None;
                self.menu_wheel_accum = 0.0;
            }
            AsyncLoadPayload::Replay {
                scene,
                replay_rig,
                initial_title,
            } => {
                let scene = *scene;
                let mut new_rrig =
                    replay_rig.map_audio(|spec| spec.map(DeferredStageAudioSpec::instantiate));
                new_rrig.virtual_mirror_enabled = self.menu.hud_config.show_virtual_mirror;
                if new_rrig.player.recording.frames.is_empty() {
                    self.menu.status_message =
                        Some("EMPTY REPLAY RECORDING (0 FRAMES)".to_string());
                }
                self.school_tracker = None;
                self.menu.active_run_mode = ActiveRunMode::SingleStage;
                self.menu.clear_active_run_attempt();
                self.menu.clear_finish_outcome();
                self.camera = Camera::from_preset(CameraPreset::Chase, scene.start_pose);
                self.rig = None;
                self.replay_rig = Some(new_rrig);
                self.set_window_title(initial_title);
                self.reload_gpu_scene(scene);
                self.keys_down.clear();
            }
        }
    }

    /// Advances an active background load, updating the GPU loading overlay every frame and
    /// performing 2-phase main-thread audio + GPU commit once the worker completes.
    /// Returns `true` when normal menu/gameplay frame updates should be skipped this frame.
    fn poll_active_load(&mut self) -> bool {
        if self.active_load.is_none() {
            return false;
        }
        self.reset_mouse_drag();
        self.reset_replay_scrub_drag();
        self.input_mgr.drain_events();
        self.input_mgr.stop_ffb();

        // Keep any retained background driving/replay audio paused while frontend music plays.
        if let Some(rig) = self.rig.as_mut()
            && let Some(audio) = rig.audio.as_mut()
        {
            audio.set_muted(rig.audio_muted);
            audio.set_vehicle_paused(true);
            audio.set_music_mode(MusicMode::Frontend);
        }
        if let Some(rrig) = self.replay_rig.as_mut()
            && let Some(audio) = rrig.audio.as_mut()
        {
            audio.set_muted(rrig.audio_muted);
            audio.set_vehicle_paused(true);
            audio.set_music_mode(MusicMode::Frontend);
        }
        if let Some(audio) = self.menu_audio.as_mut() {
            audio.set_vehicle_paused(true);
            audio.set_music_mode(MusicMode::Frontend);
        }

        let mut load = self.active_load.take().expect("checked Some");
        let from_menu_launch = load.from_menu_launch;
        let is_drive_launch = load.is_drive_launch;
        let failure_prefix = load.failure_prefix;
        match load.stage {
            AsyncLoadStage::Running { rx } => match rx.try_recv() {
                Err(mpsc::TryRecvError::Empty) => {
                    load.stage = AsyncLoadStage::Running { rx };
                    if let Some(renderer) = self.renderer.as_mut() {
                        renderer.set_menu(None);
                        renderer.set_hud(None);
                        renderer.set_loading(Some(load.to_overlay_state()));
                    }
                    self.active_load = Some(load);
                }
                Ok(Ok(payload)) => {
                    if let Ok(mut g) = load.progress.lock() {
                        g.update(0.95, "FINALIZING GPU SCENE & AUDIO...");
                    }
                    load.cancellable = false;
                    load.stage = AsyncLoadStage::PendingFinalize {
                        payload: Box::new(payload),
                        painted_finalize_frame: false,
                    };
                    if let Some(renderer) = self.renderer.as_mut() {
                        renderer.set_menu(None);
                        renderer.set_hud(None);
                        renderer.set_loading(Some(load.to_overlay_state()));
                    }
                    self.active_load = Some(load);
                }
                Ok(Err(err)) => {
                    self.fail_active_load(from_menu_launch, is_drive_launch, failure_prefix, err);
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.fail_active_load(
                        from_menu_launch,
                        is_drive_launch,
                        failure_prefix,
                        AsyncLoadError::Failed(
                            "background loader terminated unexpectedly".to_string(),
                        ),
                    );
                }
            },
            AsyncLoadStage::PendingFinalize {
                payload,
                painted_finalize_frame,
            } => {
                if !painted_finalize_frame {
                    load.stage = AsyncLoadStage::PendingFinalize {
                        payload,
                        painted_finalize_frame: true,
                    };
                    if let Some(renderer) = self.renderer.as_mut() {
                        renderer.set_loading(Some(load.to_overlay_state()));
                    }
                    self.active_load = Some(load);
                } else {
                    self.commit_loaded_payload(*payload);
                }
            }
        }
        true
    }

    fn execute_menu_command(&mut self, cmd: MenuCommand, event_loop: &ActiveEventLoop) {
        if self.execute_menu_command_headless(cmd) {
            self.input_mgr.stop_ffb();
            event_loop.exit();
        }
    }

    /// Executes a [`MenuCommand`] on the live [`ViewerApp`] state without requiring an active
    /// `winit` event loop (returns `true` only for [`MenuCommand::Quit`]).
    fn execute_menu_command_headless(&mut self, cmd: MenuCommand) -> bool {
        match cmd {
            MenuCommand::None => {}
            MenuCommand::CloseResume => {
                self.input_mgr.reset_steering_state();
                self.last_frame = Instant::now();
            }
            MenuCommand::Quit => {
                self.input_mgr.stop_ffb();
                return true;
            }
            MenuCommand::ApplyLiveSetup { setup } => {
                if matches!(self.menu.active_run_mode, ActiveRunMode::RallySchool { .. }) {
                    self.menu.status_message =
                        Some("RALLY SCHOOL SETUP IS LOCKED FOR THIS EXERCISE".to_string());
                    return false;
                }
                if let Some(rig) = self.rig.as_mut() {
                    let matches_rig = self.menu.selected_setup_identity().is_some_and(
                        |(_pack_name, id, surf)| {
                            rig.sim.config.identity.as_ref() == Some(&id)
                                && rig.sim.config.surface == surf
                        },
                    );
                    if matches_rig {
                        let preserved_name = setup.name.clone();
                        let preserved_tyre_idx = setup.tyre_compound_idx;
                        rig.sim.apply_setup(&setup, None);
                        self.menu.setup_ranges = rig.sim.config.setup_ranges.clone();
                        self.menu.setup_bumpstop_supported =
                            rig.sim.config.supports_ngp_bumpstop_overrides();
                        self.menu.setup_front_bumpstop_fallback = (
                            rig.sim.config.wheels[0].bumpstop_stiffness,
                            rig.sim.config.wheels[0].bumpstop_damping,
                            rig.sim.config.wheels[0].bumpstop_damping
                                * rig.sim.config.wheels[0].bumpstop_rebound_scale,
                        );
                        let mut extracted = rig.sim.config.extract_setup();
                        extracted.name = preserved_name;
                        extracted.tyre_compound_idx = preserved_tyre_idx;
                        self.menu.setup_doc = extracted;
                    }
                }
            }
            MenuCommand::ApplyLiveControls {
                filter,
                ffb,
                bindings,
                voice_pack,
                pacenote_style,
                pacenote_lead_s,
                fidelity_mode,
                hud_config,
            } => {
                let prev_hud = self.prev_applied_hud_config;
                self.menu.hud_config = hud_config;
                self.prev_applied_hud_config = hud_config;
                self.input_mgr.set_filter_config(filter);
                self.input_mgr.set_bindings(*bindings);
                if let Some(renderer) = self.renderer.as_mut() {
                    renderer.set_ui_locale(self.menu.build_ui_locale_labels());
                }
                if let Some(rig) = self.rig.as_mut() {
                    rig.sim.ffb_settings = ffb;
                    rig.session.set_fidelity_mode(fidelity_mode);
                    rig.virtual_mirror_enabled = hud_config.show_virtual_mirror;
                    let widget_reenabled = (hud_config.show_dash && !prev_hud.show_dash)
                        || (hud_config.show_timer && !prev_hud.show_timer)
                        || (hud_config.show_status_bar && !prev_hud.show_status_bar);
                    if !self.cli.no_hud && rig.dash_mode == HudDashMode::Off && widget_reenabled {
                        rig.dash_mode = HudDashMode::Digidash;
                    }
                    if hud_config.show_telemetry_graph {
                        rig.refresh_telemetry_hud_snapshot();
                    }
                    let voice_changed = rig.active_pacenote_voice.as_ref().is_none_or(|(v, s)| {
                        !v.eq_ignore_ascii_case(&voice_pack)
                            || !s.eq_ignore_ascii_case(&pacenote_style)
                    });
                    if voice_changed {
                        let cat = PaceNoteCatalog::load_with_options(
                            &self.cli.game_root,
                            Some(&voice_pack),
                            Some(&pacenote_style),
                        );
                        rig.session.pacenotes.set_catalog(cat);
                        if let Some(audio) = rig.audio.as_mut() {
                            audio.clear_codriver_queue();
                            audio.clear_codriver_preview();
                        }
                        rig.active_pacenote_voice = Some((voice_pack, pacenote_style));
                        rig.pacenote_catalog_reloads += 1;
                    }
                    rig.session.pacenotes.set_callout_lead_s(pacenote_lead_s);
                }
                if let Some(rrig) = self.replay_rig.as_mut() {
                    rrig.virtual_mirror_enabled = hud_config.show_virtual_mirror;
                }
                if !self.menu.open {
                    self.input_mgr.reset_steering_state();
                    self.last_frame = Instant::now();
                }
            }
            MenuCommand::LaunchDrive {
                stage_spec,
                car_sgc,
                condition,
                wet_water_override,
                countdown,
                ghost_replay,
                ghost_recording,
                setup_override,
                initial_damage,
            } => {
                if self.active_load.is_some() {
                    return false;
                }
                let sanitized_cli = sanitize_cli_for_menu_launch(&self.cli);
                let next_cli = apply_launch_drive_to_cli(
                    &sanitized_cli,
                    stage_spec.clone(),
                    car_sgc.clone(),
                    condition.clone(),
                    wet_water_override,
                    countdown,
                    ghost_replay,
                );
                let voice_pack = self.menu.active_voice_pack_id();
                let pn_style = self.menu.active_pacenote_style();
                let pn_lead = self.menu.pacenote_lead_s;

                if self.async_loading {
                    let mode_label = self.menu.loading_mode_label().to_string();
                    let (stage_name, condition_label) =
                        self.resolve_stage_loading_meta(&stage_spec, &condition);
                    let car_name = self.resolve_car_loading_name(&car_sgc);
                    let profile_name = self.menu.active_profile_name().to_string();
                    let ffb_settings = self.menu.ffb_settings;
                    let game_root = self.cli.game_root.clone();
                    let asset_cache = Arc::clone(&self.asset_cache);
                    let vfs_cache = self.vfs_cache.clone();

                    self.spawn_async_load(
                        mode_label,
                        stage_name,
                        car_name,
                        condition_label,
                        true,
                        true,
                        true,
                        "LOAD FAILED",
                        move |prog, cancel| {
                            let mut report = |frac: f32, msg: &str| {
                                if let Ok(mut g) = prog.lock() {
                                    g.update(frac, msg);
                                }
                            };
                            let (mut new_scene, mut new_rig) = build_scene_and_rig_prepared(
                                &next_cli,
                                Some((&voice_pack, &pn_style, pn_lead)),
                                &asset_cache,
                                Some(&vfs_cache),
                                &mut report,
                                Some(cancel.as_ref()),
                            )?;
                            if let Some(rig) = new_rig.as_mut() {
                                rig.launching_profile_name = profile_name;
                                rig.sim.ffb_settings = ffb_settings;
                                if let Some(setup_ov) = setup_override {
                                    match setup_ov {
                                        LaunchSetupOverride::Authored(setup) => {
                                            rig.sim.apply_setup(&setup, None);
                                        }
                                        LaunchSetupOverride::Garage {
                                            identity,
                                            surface,
                                            setup,
                                        } => {
                                            if rig.sim.config.identity.as_ref()
                                                == Some(identity.as_ref())
                                                && rig.sim.config.surface == surface
                                            {
                                                rig.sim.apply_setup(&setup, None);
                                            }
                                        }
                                    }
                                }
                                if let Some(dmg) = initial_damage {
                                    rig.sim.set_stage_start_damage(*dmg);
                                    rig.prev_detached_panels = rig.sim.state.damage.panel_detached;
                                }
                                if let Some(grec) = ghost_recording {
                                    if cancel.load(Ordering::Relaxed) {
                                        return Err(AsyncLoadError::Cancelled);
                                    }
                                    report(0.88, "LOADING GHOST VEHICLE");
                                    let (gcar, gtyre) = resolve_ghost_car_and_tyre(
                                        &game_root,
                                        &grec.header.car_path,
                                        &grec.header.physics_pack,
                                        &rig.car_sgc,
                                        next_cli.tyre,
                                        rig.stage_collision.dominant_surface(),
                                    );
                                    rig.ghost = Some(ReplayPlayer::new(*grec, false));
                                    let mut gopts = CarLoadOptions::new(gcar);
                                    gopts.tyre = gtyre;
                                    gopts.as_ghost = true;
                                    if let Err(err) = load_car_into_scene_with_cache(
                                        &game_root,
                                        &gopts,
                                        &mut new_scene,
                                        &mut |_, _| {},
                                        Some(cancel.as_ref()),
                                        &asset_cache,
                                    ) && matches!(err, RenderError::Cancelled)
                                    {
                                        return Err(AsyncLoadError::Cancelled);
                                    }
                                }
                            }
                            Ok(AsyncLoadPayload::Drive {
                                scene: Box::new(new_scene),
                                rig: new_rig.map(Box::new),
                                from_menu_launch: true,
                            })
                        },
                    );
                    return false;
                }

                // Synchronous path (headless tests / non-windowed execution).
                self.menu_audio = None;
                self.pause_menu_open = false;
                self.close_pacenote_editor();
                self.input_mgr.stop_ffb();
                self.prev_cam_eye = None;

                let build_res = build_scene_and_rig_with_caches(
                    &next_cli,
                    Some((&voice_pack, &pn_style, pn_lead)),
                    &self.asset_cache,
                    Some(&self.vfs_cache),
                );
                if let Some(((mut new_scene, mut new_rig), committed_token)) =
                    apply_launch_drive_outcome(
                        &mut self.menu,
                        &mut self.stage_results_dismissed,
                        build_res,
                    )
                {
                    if let Some(rig) = new_rig.as_mut() {
                        rig.launching_profile_name = self.menu.active_profile_name().to_string();
                        rig.run_attempt_token = committed_token;
                        rig.session
                            .set_outside_assistance_rule(outside_assistance_rule_for_menu(&self.menu));
                        rig.session.set_fidelity_mode(self.menu.fidelity_mode);
                        rig.sim.ffb_settings = self.menu.ffb_settings;
                        if let Some(setup_ov) = setup_override {
                            match setup_ov {
                                LaunchSetupOverride::Authored(setup) => {
                                    rig.sim.apply_setup(&setup, None);
                                }
                                LaunchSetupOverride::Garage {
                                    identity,
                                    surface,
                                    setup,
                                } => {
                                    if rig.sim.config.identity.as_ref()
                                        == Some(identity.as_ref())
                                        && rig.sim.config.surface == surface
                                    {
                                        rig.sim.apply_setup(&setup, None);
                                    }
                                }
                            }
                        }
                        if let Some(dmg) = initial_damage {
                            rig.sim.set_stage_start_damage(*dmg);
                            rig.prev_detached_panels = rig.sim.state.damage.panel_detached;
                        }
                        if let Some(grec) = ghost_recording {
                            let (gcar, gtyre) = resolve_ghost_car_and_tyre(
                                &self.cli.game_root,
                                &grec.header.car_path,
                                &grec.header.physics_pack,
                                &rig.car_sgc,
                                next_cli.tyre,
                                rig.stage_collision.dominant_surface(),
                            );
                            rig.ghost = Some(ReplayPlayer::new(*grec, false));
                            let mut gopts = CarLoadOptions::new(gcar);
                            gopts.tyre = gtyre;
                            gopts.as_ghost = true;
                            let _ = load_car_into_scene_with_cache(
                                &self.cli.game_root,
                                &gopts,
                                &mut new_scene,
                                &mut |_, _| {},
                                None,
                                &self.asset_cache,
                            );
                        }
                    }
                    if let Some(rig) = new_rig.as_mut() {
                        rig.virtual_mirror_enabled = self.menu.hud_config.show_virtual_mirror;
                    }
                    self.camera = Camera::from_preset(CameraPreset::Chase, new_scene.start_pose);
                    self.replay_rig = None;
                    self.rig = new_rig;
                    self.reset_school_tracker_if_active();
                    self.reload_gpu_scene(new_scene);
                    self.keys_down.clear();
                    self.input_mgr.reset_steering_state();
                    self.last_window_title.clear();
                    self.pause_menu_hovered = None;
                    self.menu_wheel_accum = 0.0;
                } else {
                    self.restore_menu_audio_if_idle();
                }
            }
            MenuCommand::LaunchReplay { replay_path } => {
                if self.active_load.is_some() {
                    return false;
                }
                if self.async_loading {
                    self.start_replay_path_async_load(replay_path, true);
                    return false;
                }
                self.menu_audio = None;
                self.pause_menu_open = false;
                self.close_pacenote_editor();
                self.input_mgr.stop_ffb();
                self.prev_cam_eye = None;
                let mut rcli = sanitize_cli_for_menu_launch(&self.cli);
                rcli.tv_cam = true;
                match build_replay_scene_and_rig_prepared(
                    &rcli,
                    &replay_path,
                    &self.asset_cache,
                    Some(&self.vfs_cache),
                    &mut |_, _| {},
                    None,
                )
                .map(|(s, p)| (s, p.map_audio(|spec| spec.map(DeferredStageAudioSpec::instantiate))))
                {
                    Ok((new_scene, mut new_rrig)) => {
                        new_rrig.virtual_mirror_enabled = self.menu.hud_config.show_virtual_mirror;
                        let initial_title = format_replay_window_title(
                            &new_rrig,
                            new_rrig.player.sample_at(0.0).as_ref(),
                        );
                        self.school_tracker = None;
                        self.menu.active_run_mode = ActiveRunMode::SingleStage;
                        self.menu.clear_active_run_attempt();
                        self.menu.clear_finish_outcome();
                        self.camera = Camera::from_preset(CameraPreset::Chase, new_scene.start_pose);
                        self.rig = None;
                        self.replay_rig = Some(new_rrig);
                        self.set_window_title(initial_title);
                        self.reload_gpu_scene(new_scene);
                        self.keys_down.clear();
                    }
                    Err(err) => {
                        self.menu.open = true;
                        self.reset_mouse_drag();
                        self.menu.status_message = Some(format!("REPLAY FAILED: {err}"));
                        self.restore_menu_audio_if_idle();
                    }
                }
            }
            MenuCommand::LaunchReplayRecording { recording, label } => {
                if self.active_load.is_some() {
                    return false;
                }
                if self.async_loading {
                    let mut rcli = sanitize_cli_for_menu_launch(&self.cli);
                    rcli.tv_cam = true;
                    let (stage_name, cond) =
                        self.resolve_stage_loading_meta(&recording.header.stage_spec, "dry");
                    let car_name = self.resolve_car_loading_name(&recording.header.car_path);
                    let asset_cache = Arc::clone(&self.asset_cache);
                    let vfs_cache = self.vfs_cache.clone();
                    self.spawn_async_load(
                        "REPLAY THEATER".to_string(),
                        stage_name,
                        car_name,
                        cond,
                        true,
                        true,
                        false,
                        "REPLAY FAILED",
                        move |prog, cancel| {
                            let mut report = |frac: f32, msg: &str| {
                                if let Ok(mut g) = prog.lock() {
                                    g.update(frac, msg);
                                }
                            };
                            let (scene, replay_rig) = build_replay_scene_from_recording_prepared(
                                &rcli,
                                *recording,
                                &label,
                                "dry",
                                &asset_cache,
                                Some(&vfs_cache),
                                &mut report,
                                Some(cancel.as_ref()),
                            )?;
                            let initial_title = format_replay_window_title(
                                &replay_rig,
                                replay_rig.player.sample_at(0.0).as_ref(),
                            );
                            Ok(AsyncLoadPayload::Replay {
                                scene: Box::new(scene),
                                replay_rig: Box::new(replay_rig),
                                initial_title,
                            })
                        },
                    );
                    return false;
                }
                self.menu_audio = None;
                self.pause_menu_open = false;
                self.close_pacenote_editor();
                self.input_mgr.stop_ffb();
                self.prev_cam_eye = None;
                let mut rcli = sanitize_cli_for_menu_launch(&self.cli);
                rcli.tv_cam = true; // Launch replays straight into `.dls` Trackside TV cameras!
                match build_replay_scene_from_recording_prepared(
                    &rcli,
                    *recording,
                    &label,
                    "dry",
                    &self.asset_cache,
                    Some(&self.vfs_cache),
                    &mut |_, _| {},
                    None,
                )
                .map(|(s, p)| (s, p.map_audio(|spec| spec.map(DeferredStageAudioSpec::instantiate))))
                {
                    Ok((new_scene, mut new_rrig)) => {
                        new_rrig.virtual_mirror_enabled = self.menu.hud_config.show_virtual_mirror;
                        let initial_title = format_replay_window_title(
                            &new_rrig,
                            new_rrig.player.sample_at(0.0).as_ref(),
                        );
                        self.school_tracker = None;
                        self.menu.active_run_mode = ActiveRunMode::SingleStage;
                        self.menu.clear_active_run_attempt();
                        self.menu.clear_finish_outcome();
                        self.camera = Camera::from_preset(CameraPreset::Chase, new_scene.start_pose);
                        self.rig = None;
                        self.replay_rig = Some(new_rrig);
                        self.set_window_title(initial_title);
                        self.reload_gpu_scene(new_scene);
                        self.keys_down.clear();
                    }
                    Err(err) => {
                        self.menu.open = true;
                        self.reset_mouse_drag();
                        self.menu.status_message = Some(format!("REPLAY FAILED: {err}"));
                        self.restore_menu_audio_if_idle();
                    }
                }
            }
            MenuCommand::LaunchRplReplay {
                rpl,
                label,
                as_ghost,
            } => {
                if self.active_load.is_some() {
                    return false;
                }
                let mut rcli = sanitize_cli_for_menu_launch(&self.cli);
                let resolved_cond = resolve_rpl_condition(&rcli, &rpl).to_string();
                if self.async_loading {
                    let stage_spec_hint = if rpl.stage_id > 0 {
                        resolve_stage_spec_for_id(&self.menu.catalog, rpl.stage_id)
                    } else {
                        label.clone()
                    };
                    let (stage_name, condition_label) =
                        self.resolve_stage_loading_meta(&stage_spec_hint, &resolved_cond);
                    if as_ghost {
                        let selected_car_sgc = self.menu.current_car().map(|c| c.sgc_rel_path.clone());
                        let car_name = selected_car_sgc
                            .as_deref()
                            .map(|c| self.resolve_car_loading_name(c))
                            .unwrap_or_else(|| "GHOST RACE".to_string());
                        let countdown_enabled = self.menu.countdown_enabled;
                        let voice_pack = self.menu.active_voice_pack_id();
                        let pn_style = self.menu.active_pacenote_style();
                        let pn_lead = self.menu.pacenote_lead_s;
                        let profile_name = self.menu.active_profile_name().to_string();
                        let ffb_settings = self.menu.ffb_settings;
                        let setup_override = selected_car_sgc.as_deref().and_then(|cs| {
                            self.menu
                                .garage_setup_override_for(cs, &stage_spec_hint, &resolved_cond)
                        });
                        let game_root = self.cli.game_root.clone();
                        let asset_cache = Arc::clone(&self.asset_cache);
                        let vfs_cache = self.vfs_cache.clone();
                        self.menu.prepare_launch_mode(ActiveRunMode::SingleStage);
                        self.spawn_async_load(
                            "GHOST RACE".to_string(),
                            stage_name,
                            car_name,
                            condition_label,
                            true,
                            true,
                            true,
                            "RPL RESIM FAILED",
                            move |prog, cancel| {
                                let report = |frac: f32, msg: &str| {
                                    if let Ok(mut g) = prog.lock() {
                                        g.update(frac, msg);
                                    }
                                };
                                if cancel.load(Ordering::Relaxed) {
                                    return Err(AsyncLoadError::Cancelled);
                                }
                                report(0.06, "SIMULATING 300 HZ DETERMINISTIC .RPL GHOST");
                                let rec = resimulate_rpl_to_recording_with_vfs(
                                    &rcli,
                                    &rpl,
                                    &label,
                                    Some(&vfs_cache),
                                )?;
                                if cancel.load(Ordering::Relaxed) {
                                    return Err(AsyncLoadError::Cancelled);
                                }
                                let car_sgc = selected_car_sgc
                                    .unwrap_or_else(|| rec.header.car_path.clone());
                                let drive_cmd = build_rpl_ghost_drive_command(
                                    &rcli,
                                    &rpl,
                                    rec,
                                    car_sgc,
                                    countdown_enabled,
                                    setup_override,
                                );
                                let MenuCommand::LaunchDrive {
                                    stage_spec,
                                    car_sgc,
                                    condition,
                                    wet_water_override,
                                    countdown,
                                    ghost_replay,
                                    ghost_recording,
                                    setup_override,
                                    ..
                                } = drive_cmd
                                else {
                                    return Err(AsyncLoadError::Failed(
                                        "invalid ghost drive command".to_string(),
                                    ));
                                };
                                let next_cli = apply_launch_drive_to_cli(
                                    &rcli,
                                    stage_spec,
                                    car_sgc,
                                    condition,
                                    wet_water_override,
                                    countdown,
                                    ghost_replay,
                                );
                                let (mut new_scene, mut new_rig) = build_scene_and_rig_prepared(
                                    &next_cli,
                                    Some((&voice_pack, &pn_style, pn_lead)),
                                    &asset_cache,
                                    Some(&vfs_cache),
                                    &mut |p, msg| report(0.24 + p * 0.66, msg),
                                    Some(cancel.as_ref()),
                                )?;
                                if let Some(rig) = new_rig.as_mut() {
                                    rig.launching_profile_name = profile_name;
                                    rig.sim.ffb_settings = ffb_settings;
                                    if let Some(setup_ov) = setup_override {
                                        match setup_ov {
                                            LaunchSetupOverride::Authored(setup) => {
                                                rig.sim.apply_setup(&setup, None);
                                            }
                                            LaunchSetupOverride::Garage {
                                                identity,
                                                surface,
                                                setup,
                                            } => {
                                                if rig.sim.config.identity.as_ref()
                                                    == Some(identity.as_ref())
                                                    && rig.sim.config.surface == surface
                                                {
                                                    rig.sim.apply_setup(&setup, None);
                                                }
                                            }
                                        }
                                    }
                                    if let Some(grec) = ghost_recording {
                                        report(0.90, "LOADING GHOST VEHICLE");
                                        let (gcar, gtyre) = resolve_ghost_car_and_tyre(
                                            &game_root,
                                            &grec.header.car_path,
                                            &grec.header.physics_pack,
                                            &rig.car_sgc,
                                            next_cli.tyre,
                                            rig.stage_collision.dominant_surface(),
                                        );
                                        rig.ghost = Some(ReplayPlayer::new(*grec, false));
                                        let mut gopts = CarLoadOptions::new(gcar);
                                        gopts.tyre = gtyre;
                                        gopts.as_ghost = true;
                                        let _ = load_car_into_scene_with_cache(
                                            &game_root,
                                            &gopts,
                                            &mut new_scene,
                                            &mut |_, _| {},
                                            Some(cancel.as_ref()),
                                            &asset_cache,
                                        );
                                    }
                                }
                                Ok(AsyncLoadPayload::Drive {
                                    scene: Box::new(new_scene),
                                    rig: new_rig.map(Box::new),
                                    from_menu_launch: true,
                                })
                            },
                        );
                    } else {
                        rcli.tv_cam = true;
                        let asset_cache = Arc::clone(&self.asset_cache);
                        let vfs_cache = self.vfs_cache.clone();
                        self.spawn_async_load(
                            "REPLAY THEATER".to_string(),
                            stage_name,
                            "RETAIL .RPL REPLAY".to_string(),
                            condition_label,
                            true,
                            true,
                            false,
                            "RPL PLAYBACK FAILED",
                            move |prog, cancel| {
                                let report = |frac: f32, msg: &str| {
                                    if let Ok(mut g) = prog.lock() {
                                        g.update(frac, msg);
                                    }
                                };
                                if cancel.load(Ordering::Relaxed) {
                                    return Err(AsyncLoadError::Cancelled);
                                }
                                report(0.06, "SIMULATING 300 HZ DETERMINISTIC .RPL");
                                let rec = resimulate_rpl_to_recording_with_vfs(
                                    &rcli,
                                    &rpl,
                                    &label,
                                    Some(&vfs_cache),
                                )?;
                                if cancel.load(Ordering::Relaxed) {
                                    return Err(AsyncLoadError::Cancelled);
                                }
                                let (scene, replay_rig) = build_replay_scene_from_recording_prepared(
                                    &rcli,
                                    rec,
                                    &label,
                                    &resolved_cond,
                                    &asset_cache,
                                    Some(&vfs_cache),
                                    &mut |p, msg| report(0.24 + p * 0.70, msg),
                                    Some(cancel.as_ref()),
                                )?;
                                let initial_title = format_replay_window_title(
                                    &replay_rig,
                                    replay_rig.player.sample_at(0.0).as_ref(),
                                );
                                Ok(AsyncLoadPayload::Replay {
                                    scene: Box::new(scene),
                                    replay_rig: Box::new(replay_rig),
                                    initial_title,
                                })
                            },
                        );
                    }
                    return false;
                }
                match resimulate_rpl_to_recording_with_vfs(
                    &rcli,
                    &rpl,
                    &label,
                    Some(&self.vfs_cache),
                ) {
                    Ok(rec) => {
                        if as_ghost {
                            let car_sgc = self.menu.current_car().map_or_else(
                                || rec.header.car_path.clone(),
                                |c| c.sgc_rel_path.clone(),
                            );
                            let setup_override = self.menu.garage_setup_override_for(
                                &car_sgc,
                                &rec.header.stage_spec,
                                &resolved_cond,
                            );
                            let drive_cmd = build_rpl_ghost_drive_command(
                                &rcli,
                                &rpl,
                                rec,
                                car_sgc,
                                self.menu.countdown_enabled,
                                setup_override,
                            );
                            self.menu.prepare_launch_mode(ActiveRunMode::SingleStage);
                            self.execute_menu_command_headless(drive_cmd);
                        } else {
                            self.menu_audio = None;
                            self.pause_menu_open = false;
                            self.close_pacenote_editor();
                            self.input_mgr.stop_ffb();
                            self.prev_cam_eye = None;
                            rcli.tv_cam = true;
                            match build_replay_scene_from_recording_prepared(
                                &rcli,
                                rec,
                                &label,
                                &resolved_cond,
                                &self.asset_cache,
                                Some(&self.vfs_cache),
                                &mut |_, _| {},
                                None,
                            )
                            .map(|(s, p)| {
                                (
                                    s,
                                    p.map_audio(|spec| {
                                        spec.map(DeferredStageAudioSpec::instantiate)
                                    }),
                                )
                            }) {
                                Ok((new_scene, mut new_rrig)) => {
                                    new_rrig.virtual_mirror_enabled =
                                        self.menu.hud_config.show_virtual_mirror;
                                    let initial_title = format_replay_window_title(
                                        &new_rrig,
                                        new_rrig.player.sample_at(0.0).as_ref(),
                                    );
                                    self.school_tracker = None;
                                    self.menu.active_run_mode = ActiveRunMode::SingleStage;
                                    self.menu.clear_active_run_attempt();
                                    self.menu.clear_finish_outcome();
                                    self.camera =
                                        Camera::from_preset(CameraPreset::Chase, new_scene.start_pose);
                                    self.rig = None;
                                    self.replay_rig = Some(new_rrig);
                                    self.set_window_title(initial_title);
                                    self.reload_gpu_scene(new_scene);
                                    self.keys_down.clear();
                                }
                                Err(err) => {
                                    self.menu.open = true;
                                    self.reset_mouse_drag();
                                    self.menu.status_message =
                                        Some(format!("RPL PLAYBACK FAILED: {err}"));
                                    self.restore_menu_audio_if_idle();
                                }
                            }
                        }
                    }
                    Err(err) => {
                        self.menu.open = true;
                        self.reset_mouse_drag();
                        self.menu.status_message = Some(format!("RPL RESIM FAILED: {err}"));
                        self.restore_menu_audio_if_idle();
                    }
                }
            }
        }
        false
    }

    fn trigger_call_for_help(&mut self) {
        let Some(rig) = self.rig.as_mut() else {
            return;
        };
        if let Some((pos, fwd, ev)) = rig
            .session
            .trigger_call_for_help_at_velocity(rig.sim.state.linear_vel_phys)
        {
            rig.sim
                .reset_to_pose(&rig.stage_collision, pos, fwd, false);
            rig.prev_gear_idx = rig.sim.state.gear_idx;
            rig.gear_shift_timer_s = 0.0;
            rig.session.sync_gear_baseline(rig.sim.state.gear_idx);
            rig.smooth_cam_eye = Vec3::NAN;
            rig.smooth_cam_target = Vec3::NAN;
            self.prev_cam_eye = None;
            self.input_mgr.reset_steering_state();
            rig.recorder.mark_reset_on_track();
            if let Some(telem) = rig.telemetry.as_mut() {
                telem.reset();
            }
            rig.tv_cam.reset();
            if let Some(renderer) = self.renderer.as_mut() {
                renderer.break_skid_anchors();
            }
            if let Some(audio) = rig.audio.as_mut() {
                audio.reset_stage_audio_with_gear(rig.sim.state.gear_idx as i32);
                if !rig.audio_muted {
                    audio.handle_stage_events(&[ev]);
                }
            }
        } else if matches!(rig.session.phase, StagePhase::Running) {
            let speed_mps = rig.sim.state.linear_vel_phys.length();
            if !speed_mps.is_finite() || speed_mps > CALL_FOR_HELP_MAX_SPEED_MPS {
                rig.session.show_notice(
                    "CALL FOR HELP",
                    "STOP VEHICLE (<5 KM/H) TO RECOVER",
                    BannerKind::Warning,
                );
            }
        }
    }

    fn trigger_full_restart(&mut self) {
        self.stage_results_dismissed = false;
        self.prev_cam_eye = None;
        self.close_pacenote_editor();
        self.input_mgr.stop_ffb();
        self.input_mgr.reset_steering_state();
        self.menu.clear_finish_outcome();
        self.reset_school_tracker_if_active();
        self.last_frame = Instant::now();
        if let Some(rig) = self.rig.as_mut() {
            rig.sim.reset(&rig.stage_collision);
            rig.session.reset();
            rig.recorder.reset();
            rig.practice_rewind.clear();
            rig.practice_checkpoint = None;
            rig.telemetry_history.clear();
            rig.refresh_telemetry_hud_snapshot();
            rig.pb_submitted = false;
            rig.prev_gear_idx = rig.sim.state.gear_idx;
            rig.gear_shift_timer_s = 0.0;
            rig.smooth_cam_eye = Vec3::NAN;
            rig.smooth_cam_target = Vec3::NAN;
            rig.prev_detached_panels = rig.sim.state.damage.panel_detached;
            rig.spectator_reset_cooldown_s = 0.0;
            if let Some(telem) = rig.telemetry.as_mut() {
                telem.reset();
            }
            rig.tv_cam.reset();
            if let Some(audio) = rig.audio.as_mut() {
                audio.reset_stage_audio_with_gear(rig.sim.state.gear_idx as i32);
            }
            if let Some(renderer) = self.renderer.as_mut() {
                renderer.clear_effects();
                renderer.invalidate_car_deformation();
            }
        } else if self.replay_rig.is_some() {
            if let Some(rrig) = self.replay_rig.as_mut() {
                rrig.player.paused = false;
            }
            self.seek_replay_to(0.0);
        }
    }

    fn capture_practice_snapshot(&self) -> Option<PracticeSnapshot> {
        let rig = self.rig.as_ref()?;
        Some(PracticeSnapshot {
            vehicle: rig.sim.capture_snapshot(),
            session: rig.session.capture_snapshot(),
            school: self.school_tracker.clone(),
            race_time_s: rig.session.race_time_s,
            distance_m: rig.session.projection.distance_m,
        })
    }

    fn sync_after_practice_restore(&mut self, clear_effects: bool) {
        self.prev_cam_eye = None;
        self.input_mgr.stop_ffb();
        self.input_mgr.reset_steering_state();
        self.last_frame = Instant::now();
        if let Some(rig) = self.rig.as_mut() {
            rig.prev_gear_idx = rig.sim.state.gear_idx;
            rig.gear_shift_timer_s = 0.0;
            rig.session.sync_gear_baseline(rig.sim.state.gear_idx);
            rig.prev_detached_panels = rig.sim.state.damage.panel_detached;
            rig.spectator_reset_cooldown_s = 0.0;
            rig.last_inputs = CarInputs {
                auto_shift: rig.auto_shift,
                manual_clutch: rig.manual_clutch,
                ..CarInputs::default()
            };
            rig.smooth_cam_eye = Vec3::NAN;
            rig.smooth_cam_target = Vec3::NAN;
            rig.tv_cam.reset();
            if let Some(telem) = rig.telemetry.as_mut() {
                telem.reset();
            }
            if let Some(audio) = rig.audio.as_mut() {
                audio.reset_stage_audio_for_state(&rig.sim.state);
            }
        }
        if let Some(renderer) = self.renderer.as_mut() {
            renderer.break_skid_anchors();
            renderer.invalidate_car_deformation();
            renderer.reset_triggered_characters();
            if clear_effects {
                renderer.clear_effects();
            }
        }
    }

    /// Rewinds the active `Running` stage by ~4.0 s from the rolling ring buffer (`[Z]`),
    /// monotonically tainting the run (`practice_tainted = true`) so it never records official PBs.
    fn trigger_quick_rewind(&mut self) -> bool {
        if self.menu.open
            || self.pause_menu_open
            || self.pacenote_editor.is_some()
            || self.replay_rig.is_some()
        {
            return false;
        }
        let restored = {
            let Some(rig) = self.rig.as_mut() else {
                return false;
            };
            if rig.cam_mode == DriveCameraMode::FreeFly
                || !matches!(rig.session.phase, StagePhase::Running)
            {
                return false;
            }
            let Some(snap) = rig
                .practice_rewind
                .rewind_by(rig.session.race_time_s, REWIND_STEP_S)
            else {
                rig.session.show_notice(
                    "QUICK REWIND",
                    "NO EARLIER HISTORY AVAILABLE",
                    BannerKind::Warning,
                );
                return false;
            };
            rig.sim.restore_snapshot(&snap.vehicle);
            rig.session.restore_snapshot(
                &snap.session,
                rig.sim.state.forward_speed_mps,
                "QUICK REWIND",
                format!("REWOUND TO {} (PRACTICE - NO PB)", format_stage_time(snap.race_time_s)),
            );
            rig.recorder.truncate_to_time(rig.session.race_time_s);
            rig.telemetry_history.truncate_after(rig.session.race_time_s);
            rig.refresh_telemetry_hud_snapshot();
            snap.school
        };
        self.school_tracker = restored;
        self.sync_after_practice_restore(false);
        true
    }

    /// Drops a repeatable custom practice checkpoint (`[`) at the current live position without
    /// tainting the run until recalled.
    fn trigger_drop_checkpoint(&mut self) -> bool {
        if self.menu.open
            || self.pause_menu_open
            || self.pacenote_editor.is_some()
            || self.replay_rig.is_some()
        {
            return false;
        }
        let can_drop = self.rig.as_ref().is_some_and(|r| {
            r.cam_mode != DriveCameraMode::FreeFly && matches!(r.session.phase, StagePhase::Running)
        });
        if !can_drop {
            return false;
        }
        let Some(snap) = self.capture_practice_snapshot() else {
            return false;
        };
        if let Some(rig) = self.rig.as_mut() {
            let km = ((snap.distance_m - rig.session.markers.start_m).max(0.0)) * 0.001;
            let label = format!("CP @ {km:.2} KM");
            rig.practice_checkpoint = Some(PracticeCheckpoint {
                snapshot: snap,
                label: label.clone(),
            });
            rig.session.show_notice(
                "CHECKPOINT SET",
                format!("{label} - PRESS []] TO RECALL"),
                BannerKind::Split,
            );
            return true;
        }
        false
    }

    /// Recalls the saved custom checkpoint (`]`) repeatedly without deleting it, tainting the run
    /// (`practice_tainted = true`). Allowed during `Running` or a practice-tainted `Finished` run.
    fn trigger_recall_checkpoint(&mut self) -> bool {
        if self.menu.open
            || self.pause_menu_open
            || self.pacenote_editor.is_some()
            || self.replay_rig.is_some()
        {
            return false;
        }
        let restored_school = {
            let Some(rig) = self.rig.as_mut() else {
                return false;
            };
            if rig.cam_mode == DriveCameraMode::FreeFly {
                return false;
            }
            let allowed_phase = matches!(rig.session.phase, StagePhase::Running)
                || matches!(rig.session.phase, StagePhase::Finished(ref res) if res.practice_tainted);
            if !allowed_phase {
                return false;
            }
            let Some(cp) = rig.practice_checkpoint.clone() else {
                rig.session.show_notice(
                    "NO CHECKPOINT",
                    "PRESS [[] FIRST TO DROP CHECKPOINT",
                    BannerKind::Warning,
                );
                return false;
            };
            rig.sim.restore_snapshot(&cp.snapshot.vehicle);
            rig.session.restore_snapshot(
                &cp.snapshot.session,
                rig.sim.state.forward_speed_mps,
                "CHECKPOINT RECALLED",
                format!("{} (PRACTICE - NO PB)", cp.label),
            );
            rig.pb_submitted = false;
            rig.recorder.truncate_to_time(rig.session.race_time_s);
            rig.practice_rewind.clear();
            rig.practice_rewind.push_immediate(cp.snapshot.clone());
            rig.telemetry_history.clear();
            rig.refresh_telemetry_hud_snapshot();
            cp.snapshot.school
        };
        self.stage_results_dismissed = false;
        self.menu.clear_finish_outcome();
        self.school_tracker = restored_school;
        self.sync_after_practice_restore(false);
        true
    }

    /// Jumps instantly to `Start`, `Split1`, or `Split2` (`7`/`8`/`9` or Pause Menu items `4/5/6`)
    /// with zero countdown, grounded pose, safe split guards, and `practice_tainted = true`.
    fn trigger_sector_jump(&mut self, sector: PracticeSector) -> bool {
        if self.menu.open || self.pacenote_editor.is_some() || self.replay_rig.is_some() {
            return false;
        }
        let jumped = {
            let Some(rig) = self.rig.as_mut() else {
                return false;
            };
            if rig.cam_mode == DriveCameraMode::FreeFly {
                return false;
            }
            if matches!(rig.session.phase, StagePhase::Finished(ref res) if !res.practice_tainted) {
                return false;
            }
            let start_pose = rig.sim.spawn_pose_phys();
            let Some((pos, fwd, _dist_m)) = rig.session.jump_to_sector(sector, start_pose) else {
                rig.session.show_notice(
                    "SECTOR JUMP UNAVAILABLE",
                    "STAGE TOO SHORT FOR SPLIT SECTOR",
                    BannerKind::Warning,
                );
                return false;
            };
            rig.sim.reset_to_pose(&rig.stage_collision, pos, fwd, true);
            rig.pb_submitted = false;
            rig.recorder.reset();
            if sector == PracticeSector::Start {
                rig.recorder.mark_reset_to_start();
            } else {
                rig.recorder.mark_reset_on_track();
            }
            rig.practice_rewind.clear();
            rig.telemetry_history.clear();
            rig.refresh_telemetry_hud_snapshot();
            true
        };
        if !jumped {
            return false;
        }
        self.stage_results_dismissed = false;
        self.menu.clear_finish_outcome();
        self.reset_school_tracker_if_active();
        if let Some(snap) = self.capture_practice_snapshot()
            && let Some(rig) = self.rig.as_mut()
        {
            rig.practice_rewind.push_immediate(snap);
        }
        self.sync_after_practice_restore(true);
        true
    }

    fn update_frame(&mut self, dt: f32) {
        if self.poll_active_load() {
            return;
        }
        if self.menu.open {
            self.reset_mouse_drag();
            self.reset_replay_scrub_drag();
            self.input_mgr.drain_events();
            self.input_mgr.stop_ffb();
            self.turntable_orbit.step(dt, self.turntable_dragging);
            if !matches!(self.menu.active_tab, MenuTab::SingleStage | MenuTab::Garage) {
                self.reset_turntable_drag();
            }
            self.update_turntable_preview();
            let music_mode = if self.menu.in_service_park() {
                MusicMode::ServicePark
            } else {
                MusicMode::Frontend
            };
            if let Some(rig) = self.rig.as_mut()
                && let Some(audio) = rig.audio.as_mut()
            {
                audio.set_muted(rig.audio_muted);
                audio.set_vehicle_paused(true);
                audio.set_music_mode(music_mode);
            }
            if let Some(rrig) = self.replay_rig.as_mut()
                && let Some(audio) = rrig.audio.as_mut()
            {
                audio.set_muted(rrig.audio_muted);
                audio.set_vehicle_paused(true);
                audio.set_music_mode(music_mode);
            }
            if let Some(audio) = self.menu_audio.as_mut() {
                audio.set_vehicle_paused(true);
                audio.set_music_mode(music_mode);
            }
            if let Some(renderer) = self.renderer.as_mut() {
                renderer.set_hud(None);
                renderer.set_menu(Some(self.menu.to_overlay_state()));
            }
            return;
        }
        self.clear_turntable_preview();
        if let Some(renderer) = self.renderer.as_mut() {
            renderer.set_menu(None);
        }

        // In-Stage Pause Menu modal: freeze physics/stage clock, play subtle frontend music & keep UI SFX live.
        if self.pause_menu_open {
            self.reset_mouse_drag();
            self.reset_replay_scrub_drag();
            self.input_mgr.drain_events();
            self.input_mgr.stop_ffb();
            let pause_overlay = self.build_pause_overlay();
            let school_prompt = self
                .school_tracker
                .as_ref()
                .map(SchoolTriggerSession::hud_objective_prompt);
            let bindings = self.input_mgr.bindings().clone();
            if let Some(rig) = self.rig.as_mut() {
                if let Some(audio) = rig.audio.as_mut() {
                    audio.set_muted(rig.audio_muted);
                    audio.set_vehicle_paused(true);
                    audio.set_music_mode(MusicMode::Frontend);
                }
                if let Some(renderer) = self.renderer.as_mut() {
                    sync_renderer_to_sim_localized(
                        renderer,
                        rig,
                        pause_overlay,
                        None,
                        school_prompt,
                        &bindings,
                        Some(&self.menu),
                    );
                }
            }
            return;
        }

        // Split-Wings In-Game Pacenote Editor modal (`[O]` / Pause Menu): freeze physics, stage
        // clock, FFB, and stage audio (`MusicMode::Off` for crisp UI-bus audition playback) while
        // keeping the live 3D corner view clear in the center corridor.
        if self.pacenote_editor.is_some() {
            self.reset_mouse_drag();
            self.reset_replay_scrub_drag();
            self.input_mgr.drain_events();
            self.input_mgr.stop_ffb();
            let editor_overlay = self.build_pacenote_editor_overlay();
            let bindings = self.input_mgr.bindings().clone();
            if let Some(rig) = self.rig.as_mut() {
                if let Some(audio) = rig.audio.as_mut() {
                    audio.set_muted(rig.audio_muted);
                    audio.set_vehicle_paused(true);
                    audio.set_music_mode(MusicMode::Off);
                }
                if let Some(renderer) = self.renderer.as_mut() {
                    sync_renderer_to_sim_localized(
                        renderer,
                        rig,
                        None,
                        None,
                        None,
                        &bindings,
                        Some(&self.menu),
                    );
                    let (mirror_rtt, _) = resolve_rearview_mirror_flags(rig.cam_mode, false);
                    renderer.set_rearview_mirror(mirror_rtt, false);
                    let mut hud = build_hud_state_localized(
                        rig,
                        None,
                        None,
                        None,
                        &bindings,
                        Some(&self.menu),
                    );
                    hud.virtual_mirror_active = false;
                    hud.pacenote_editor = editor_overlay;
                    renderer.set_hud(Some(hud));
                }
            } else {
                self.pacenote_editor = None;
            }
            return;
        }

        // Replay Playback mode (preserves full `dt <= 0.10` cadence for 10 Hz replay stepping).
        if self.replay_rig.is_some() {
            self.input_mgr.drain_events();
            self.input_mgr.stop_ffb();
        }
        if self
            .replay_rig
            .as_ref()
            .is_some_and(|rrig| rrig.cam_mode == DriveCameraMode::FreeFly)
        {
            self.update_free_camera(dt);
        }
        if let Some(rrig) = self.replay_rig.as_mut() {
            if let Some(pose) = rrig.player.advance(dt) {
                // Detect loop wrap (including sub-50 ms loops via `pose.wrapped`), seek, or
                // initial discontinuity so replay audio resets cleanly without wheel-spin spikes
                // or false gear-shift clunks.
                let wrapped = pose.wrapped || (pose.frame.time_s + 1e-4 < rrig.prev_replay_time_s);
                let discontinuity = wrapped || rrig.replay_just_seeked;
                rrig.replay_just_seeked = false;
                if discontinuity {
                    self.prev_cam_eye = None;
                    rrig.smooth_cam_eye = Vec3::NAN;
                    rrig.smooth_cam_target = Vec3::NAN;
                    rrig.prev_replay_pos_r = None;
                    rrig.prev_replay_wheel_spin = pose.cumulative_wheel_travel_rad;
                    rrig.prev_replay_gear = pose.frame.gear_idx;
                    rrig.gear_shift_timer_s = 0.0;
                    rrig.tv_cam.reset();
                    if let Some(renderer) = self.renderer.as_mut() {
                        renderer.reset_triggered_characters();
                        renderer.clear_windscreen();
                    }
                }

                // Keep continuous lap-aware driveline projection updated across camera modes via
                // one committed recorded-frame cursor + pure display derivation shared identically
                // by live playback and seek/wrap.
                let car_pos_phys = Vec3::from(pose.frame.car_origin_phys);
                let (proj, reanchored) = rrig.driveline.advance_replay_cursor(
                    &rrig.player.recording.frames,
                    pose.frame.time_s,
                    car_pos_phys,
                    pose.frame.flags,
                    &mut rrig.tv_driveline_cursor,
                    discontinuity,
                );
                rrig.tv_driveline_proj = Some(proj);
                if reanchored && !discontinuity {
                    self.prev_cam_eye = None;
                    rrig.smooth_cam_eye = Vec3::NAN;
                    rrig.smooth_cam_target = Vec3::NAN;
                    rrig.tv_cam.reset();
                }

                // Compute replay camera FIRST so 3D distance, cone angle, Doppler, and pan reflect
                // the current frame's actual listener pose.
                if rrig.cam_mode == DriveCameraMode::TracksideTv {
                    let tv = rrig.tv_cam.evaluate(proj.distance_m, car_pos_phys, Vec3::ZERO, dt);
                    rrig.last_tv_frame = Some(tv);
                    rrig.smooth_cam_eye = tv.eye_render;
                    rrig.smooth_cam_target = tv.target_render;
                    self.camera = Camera::look_at(tv.eye_render, tv.target_render, tv.fov_deg);
                } else {
                    rrig.last_tv_frame = None;
                    if rrig.cam_mode != DriveCameraMode::FreeFly {
                        let aspect = self.width as f32 / self.height.max(1) as f32;
                        self.camera = compute_chase_camera_from_pose(
                            pose.body_render_mat,
                            pose.render_cog_pos,
                            pose.render_forward,
                            self.scene.car_ini.as_ref(),
                            self.scene.car_ground_offset_y,
                            aspect,
                            rrig.cam_mode,
                            &mut rrig.smooth_cam_eye,
                            &mut rrig.smooth_cam_target,
                            dt,
                        );
                    }
                }

                let cam_vel_render = if let Some(prev) = self.prev_cam_eye
                    && dt > 1e-4
                {
                    let v = (self.camera.eye - prev) / dt;
                    if v.length() < 90.0 { v } else { Vec3::ZERO }
                } else {
                    Vec3::ZERO
                };
                self.prev_cam_eye = Some(self.camera.eye);

                let replay_fwd_disp = rrig.prev_replay_pos_r.and_then(|prev_pos| {
                    let d = pose.render_cog_pos - prev_pos;
                    (d.length_squared() > 1e-6)
                        .then(|| d.dot(pose.render_forward.normalize_or(Vec3::NEG_Z)))
                });
                let car_vel_r = if let Some(prev_pos) = rrig.prev_replay_pos_r
                    && dt > 1e-4
                    && !rrig.player.paused
                {
                    let v = (pose.render_cog_pos - prev_pos) / dt;
                    if v.length() < 120.0 { v } else { Vec3::ZERO }
                } else {
                    pose.render_forward.normalize_or(Vec3::Z) * (pose.frame.speed_kmh / 3.6)
                };
                rrig.prev_replay_pos_r = Some(pose.render_cog_pos);

                let interior = rrig.cam_mode.is_interior();
                let to_cam = self.camera.eye - pose.render_cog_pos;
                let cam_dist_m = if interior { 0.5 } else { to_cam.length() };
                let cam_cone_deg = if interior || cam_dist_m <= 1e-3 {
                    0.0
                } else {
                    (to_cam / cam_dist_m)
                        .dot(pose.render_forward.normalize_or(Vec3::Z))
                        .clamp(-1.0, 1.0)
                        .acos()
                        .to_degrees()
                };
                let doppler_ratio = if matches!(
                    rrig.cam_mode,
                    DriveCameraMode::TracksideTv | DriveCameraMode::TracksideHero
                ) && cam_dist_m > 0.5
                    && !rrig.player.paused
                {
                    let to_car = pose.render_cog_pos - self.camera.eye;
                    let v_radial = (car_vel_r - cam_vel_render).dot(to_car / cam_dist_m);
                    (343.0 / (343.0 + v_radial).max(200.0)).clamp(0.78, 1.28)
                } else {
                    1.0
                };
                let cam_right = self.camera.right();
                let source_pan = if interior || cam_dist_m <= 1e-3 {
                    0.0
                } else {
                    ((pose.render_cog_pos - self.camera.eye) / cam_dist_m)
                        .dot(cam_right)
                        .clamp(-1.0, 1.0)
                };
                let car_fwd = pose.render_forward.normalize_or(Vec3::NEG_Z);
                let car_up = pose.body_render_mat.y_axis.truncate().normalize_or(Vec3::Y);
                let car_right = car_up.cross(car_fwd).normalize_or(Vec3::X);
                let wheel_pans = AudioEngine::compute_wheel_pans(
                    pose.render_cog_pos.to_array(),
                    car_right.to_array(),
                    car_fwd.to_array(),
                    self.camera.eye.to_array(),
                    cam_right.to_array(),
                    interior,
                );

                let frame_dt = (pose.frame.time_s - rrig.prev_replay_time_s).max(0.0);
                // Measure wheel speeds directly from `ReplayPlayer`'s monotonic cumulative wheel
                // travel (`pose.cumulative_wheel_travel_rad`, `unwrapped_spin = true`) so skipped
                // frames, reversals, or variable display cadences never re-unwrap or lose tread travel!
                let wheel_speeds_kmh = if discontinuity {
                    [pose.frame.speed_kmh.abs().clamp(0.0, 350.0); 4]
                } else {
                    compute_replay_wheel_speeds_kmh(
                        rrig.prev_replay_wheel_spin,
                        pose.cumulative_wheel_travel_rad,
                        frame_dt,
                        pose.frame.speed_kmh,
                        pose.frame.gear_idx,
                        true,
                        replay_fwd_disp,
                        [false; 4],
                    )
                };
                // Use recorded per-wheel contact flags when present (eliminates airborne false-grounded
                // contacts when car full-droop jounce is shallower than -0.175 m, e.g. stock Xsara!).
                let wheel_grounded = pose.frame.wheel_grounded();
                let surf_class = SurfaceAudioClass::from_surface_type(
                    rrig.surface_db
                        .material(pose.frame.surface_id)
                        .surface_type,
                );
                let old_gear = rrig.prev_replay_gear;
                let new_gear = pose.frame.gear_idx;
                rrig.prev_replay_time_s = pose.frame.time_s;
                rrig.prev_replay_wheel_spin = pose.cumulative_wheel_travel_rad;
                rrig.prev_replay_gear = new_gear;
                if !discontinuity && !rrig.player.paused && new_gear != old_gear {
                    rrig.gear_shift_timer_s = 0.50;
                } else if !rrig.player.paused {
                    rrig.gear_shift_timer_s =
                        (rrig.gear_shift_timer_s - dt * rrig.player.speed_scale).max(0.0);
                }

                // Always keep replay audio telemetry updated even when muted so unmute resumes cleanly.
                if let Some(audio) = rrig.audio.as_mut() {
                    audio.set_muted(rrig.audio_muted);
                    audio.set_vehicle_paused(rrig.player.paused);
                    audio.set_music_mode(if rrig.player.paused && !rrig.scrub_dragging {
                        MusicMode::Replay
                    } else {
                        MusicMode::Off
                    });
                    if discontinuity {
                        // Publish atomic `(reset_gen, new_gear)` BEFORE updating telemetry so no
                        // audio callback can ever observe `new_gear` prior to resetting FMOD!
                        audio.reset_stage_audio_with_gear(i32::from(new_gear));
                    }
                    audio.update_replay_frame(&ReplayAudioFrame {
                        engine_rpm: pose.frame.engine_rpm,
                        throttle: pose.frame.throttle,
                        brake: pose.frame.brake,
                        speed_mps: pose.frame.speed_kmh / 3.6,
                        gear_idx: i32::from(new_gear),
                        wheel_speeds_kmh,
                        wheel_grounded,
                        wheel_surfaces: [surf_class; 4],
                        interior_view: interior,
                        paused: rrig.player.paused,
                        camera_distance_m: cam_dist_m,
                        camera_cone_deg: cam_cone_deg,
                        doppler_ratio,
                        source_pan,
                        wheel_pans,
                    });
                    if !discontinuity && !rrig.player.paused && new_gear != old_gear {
                        audio.handle_stage_events(&[StageEvent::GearChanged {
                            old_gear: usize::from(old_gear),
                            new_gear: usize::from(new_gear),
                        }]);
                    }
                }
                if let Some(renderer) = self.renderer.as_mut() {
                    let dt_precip = if rrig.player.paused {
                        0.0
                    } else {
                        dt * rrig.player.speed_scale
                    };
                    sync_renderer_to_replay_pose_localized(
                        renderer,
                        rrig,
                        &pose,
                        car_vel_r,
                        dt_precip,
                        Some(&self.menu),
                    );
                }
                let needs_title = self.last_window_title.is_empty()
                    || self.last_title_update.elapsed().as_millis() >= 100;
                if needs_title {
                    let title = format_replay_window_title(rrig, Some(&pose));
                    if let Some(w) = &self.window {
                        w.set_title(&title);
                    }
                    self.last_window_title = title;
                    self.last_title_update = Instant::now();
                }
            } else {
                // Empty interactive replay (0 frames): pause audio, present a clear warning banner
                // & status message instead of silently freezing on the start pose.
                if let Some(audio) = rrig.audio.as_mut() {
                    audio.set_muted(rrig.audio_muted);
                    audio.set_vehicle_paused(true);
                    audio.set_music_mode(MusicMode::Replay);
                }
                if let Some(renderer) = self.renderer.as_mut() {
                    let (mirror_rtt, mirror_virtual) =
                        resolve_rearview_mirror_flags(rrig.cam_mode, rrig.virtual_mirror_enabled);
                    renderer.set_rearview_mirror(mirror_rtt, mirror_virtual);
                    renderer.set_hud(Some(build_empty_replay_hud_state(rrig)));
                }
                if self.menu.status_message.is_none() {
                    self.menu.status_message = Some("EMPTY REPLAY RECORDING (0 FRAMES)".to_string());
                }
                let title = format_replay_window_title(rrig, None);
                if self.last_window_title != title {
                    if let Some(w) = &self.window {
                        w.set_title(&title);
                    }
                    self.last_window_title = title;
                    self.last_title_update = Instant::now();
                }
            }
            return;
        }

        // Clamp live-driving `dt` to `VehicleSim::update`'s 0.05 s ceiling so physics, stage clock,
        // countdown, pacenotes, replay recording, Rally School triggers, and UDP telemetry share one
        // locked timebase even during 50–100 ms hitches.
        let drive_dt = dt.clamp(0.0, 0.05);

        let driving_keys = self.is_driving_controls_active();
        let auto_shift = self.rig.as_ref().is_none_or(|r| r.auto_shift);
        let manual_clutch = self.rig.as_ref().is_some_and(|r| r.manual_clutch);
        let cur_speed_mps = self
            .rig
            .as_ref()
            .map_or(0.0, |r| r.sim.state.forward_speed_mps.abs());
        let (inputs, pad_actions, pad_used) = self.input_mgr.poll(
            &self.keys_down,
            driving_keys,
            auto_shift,
            manual_clutch,
            cur_speed_mps,
            drive_dt,
        );
        self.step_live_drive_frame(drive_dt, inputs, pad_actions, pad_used);
    }

    fn step_live_drive_frame(
        &mut self,
        drive_dt: f32,
        mut inputs: CarInputs,
        pad_actions: crate::input::PadActions,
        pad_used: bool,
    ) {
        if pad_actions.call_for_help {
            self.trigger_call_for_help();
        }
        let restarted_this_frame = pad_actions.restart;
        if restarted_this_frame {
            self.trigger_full_restart();
            inputs = CarInputs {
                auto_shift: self.rig.as_ref().is_none_or(|r| r.auto_shift),
                ..CarInputs::default()
            };
        }

        let bindings = self.input_mgr.bindings().clone();
        if let Some(rig) = self.rig.as_mut() {
            if pad_actions.cycle_cam {
                rig.cam_mode = rig.cam_mode.next();
                rig.smooth_cam_eye = Vec3::NAN;
                rig.smooth_cam_target = Vec3::NAN;
                self.prev_cam_eye = None;
            }
            if pad_actions.toggle_auto_shift {
                rig.auto_shift = !rig.auto_shift;
                inputs.auto_shift = rig.auto_shift;
            }
            if !restarted_this_frame {
                if pad_actions.shift_up && rig.cam_mode != DriveCameraMode::FreeFly {
                    rig.sim.shift_up();
                }
                if pad_actions.shift_down && rig.cam_mode != DriveCameraMode::FreeFly {
                    rig.sim.shift_down();
                }
            }

            if pad_used {
                rig.input_label = "PAD".to_string();
            } else if inputs.throttle > 0.0 || inputs.brake > 0.0 || inputs.steer.abs() > 0.0 {
                rig.input_label = "KB".to_string();
            }

            rig.last_inputs = inputs;
            let mut events = if restarted_this_frame {
                Vec::new()
            } else {
                rig.sim.update(&rig.stage_collision, inputs, drive_dt);
                if rig.sim.state.gear_idx != rig.prev_gear_idx {
                    rig.prev_gear_idx = rig.sim.state.gear_idx;
                    rig.gear_shift_timer_s = 0.50;
                } else {
                    rig.gear_shift_timer_s = (rig.gear_shift_timer_s - drive_dt).max(0.0);
                }
                rig.session.update(&rig.sim.state, &inputs, drive_dt)
            };
            if !restarted_this_frame {
                let pushed = rig
                    .telemetry_history
                    .sample_live(&rig.session, &rig.sim, &inputs, drive_dt);
                if pushed && self.menu.hud_config.show_telemetry_graph {
                    rig.refresh_telemetry_hud_snapshot();
                }
            }
            rig.spectator_reset_cooldown_s = (rig.spectator_reset_cooldown_s - drive_dt).max(0.0);
            if !restarted_this_frame
                && matches!(rig.session.phase, StagePhase::Running)
                && rig.sim.state.spectator_zone_hit
                && rig.spectator_reset_cooldown_s <= 0.0
                && let Some((pos, fwd, ev)) = rig.session.trigger_spectator_recovery()
            {
                rig.sim
                    .reset_to_pose(&rig.stage_collision, pos, fwd, false);
                rig.prev_gear_idx = rig.sim.state.gear_idx;
                rig.gear_shift_timer_s = 0.0;
                rig.session.sync_gear_baseline(rig.sim.state.gear_idx);
                rig.smooth_cam_eye = Vec3::NAN;
                rig.smooth_cam_target = Vec3::NAN;
                self.prev_cam_eye = None;
                self.input_mgr.reset_steering_state();
                rig.recorder.mark_reset_on_track();
                if let Some(telem) = rig.telemetry.as_mut() {
                    telem.reset();
                }
                rig.tv_cam.reset();
                if let Some(audio) = rig.audio.as_mut() {
                    audio.reset_stage_audio_with_gear(rig.sim.state.gear_idx as i32);
                }
                if let Some(renderer) = self.renderer.as_mut() {
                    renderer.break_skid_anchors();
                }
                rig.spectator_reset_cooldown_s = 1.5;
                events.push(ev);
            }
            let mut school_updated_this_tick = false;
            if !restarted_this_frame && matches!(rig.session.phase, StagePhase::Running) {
                rig.recorder
                    .record_step(rig.session.race_time_s, &rig.sim.state, &inputs, drive_dt);
                school_updated_this_tick = step_school_tracker_and_maybe_finish(
                    &mut rig.session,
                    self.school_tracker.as_mut(),
                    rig.sim.state.cog_pos_phys,
                    rig.sim.state.speed_kmh,
                    rig.sim.state.angular_vel_phys.z,
                    &inputs,
                    drive_dt,
                    &mut events,
                );
                if matches!(rig.session.phase, StagePhase::Running) {
                    let school_ref = &self.school_tracker;
                    let sim_ref = &rig.sim;
                    let sess_ref = &rig.session;
                    rig.practice_rewind.maybe_capture(drive_dt, || PracticeSnapshot {
                        vehicle: sim_ref.capture_snapshot(),
                        session: sess_ref.capture_snapshot(),
                        school: school_ref.clone(),
                        race_time_s: sess_ref.race_time_s,
                        distance_m: sess_ref.projection.distance_m,
                    });
                }
            }

            // Persist personal best + replay (.rbrrpl + authentic .gho) and feed Rally/School/Hotseat!
            if !restarted_this_frame
                && !rig.pb_submitted
                && let StagePhase::Finished(res) = &rig.session.phase
            {
                rig.pb_submitted = true;
                self.stage_results_dismissed = false;
                if !school_updated_this_tick
                    && let Some(tracker) = self.school_tracker.as_mut()
                {
                    let spline_offset =
                        (rig.sim.state.cog_pos_phys - rig.session.projection.nearest_point)
                            .to_array();
                    tracker.update_with_pose_inputs(
                        rig.sim.state.speed_kmh,
                        rig.sim.state.angular_vel_phys.z,
                        inputs.throttle,
                        inputs.brake,
                        inputs.handbrake,
                        Some(rig.session.projection.distance_m),
                        Some(spline_offset),
                        rig.session.is_off_track(),
                        drive_dt,
                    );
                }
                rig.recorder
                    .record_final_step(res.raw_time_s, &rig.sim.state, &inputs);
                let rec = rig.recorder.finish(res.raw_time_s, res.penalties_s);
                if let Some(explicit) = &rig.record_out_path
                    && let Err(err) = save_explicit_interactive_replay(explicit, &rec)
                {
                    eprintln!("Warning: {err}");
                    self.menu.status_message = Some(format!("REPLAY SAVE FAILED: {err}"));
                }
                let pb_rpl_path = self.menu.replay_path_for_stage(&rig.stage_spec);
                let school_eval = evaluate_viewer_school_grade(
                    &self.menu,
                    self.school_tracker.as_ref(),
                    res.total_time_s,
                );
                let practice_tainted = res.practice_tainted;
                // CRITICAL: never consume the Campaign/Hotseat one-shot attempt token on a
                // practice-tainted finish so pressing `[R]` still retains an official attempt!
                let attempt_token = if practice_tainted {
                    None
                } else {
                    rig.run_attempt_token.take()
                };
                let mut saved_pb_replay_path: Option<String> = None;
                if self.menu.would_record_pb(
                    &rig.stage_spec,
                    res.total_time_s,
                    &school_eval,
                    attempt_token,
                    practice_tainted,
                ) {
                    match rec.save_to_file(&pb_rpl_path) {
                        Ok(()) => {
                            saved_pb_replay_path =
                                Some(pb_rpl_path.to_string_lossy().to_string());
                        }
                        Err(err) => {
                            eprintln!(
                                "Warning: failed to save PB replay '{}': {err}",
                                pb_rpl_path.display()
                            );
                        }
                    }
                    let stage_id = resolve_stage_id_from_spec(&rig.stage_spec);
                    if stage_id != 0 {
                        let car_slot =
                            resolve_car_slot_from_cars_ini(&self.cli.game_root, &rig.car_sgc)
                                .unwrap_or(0) as u16;
                        let gho_path = pb_rpl_path.with_extension("gho");
                        if let Some(parent) = gho_path.parent()
                            && !parent.as_os_str().is_empty()
                        {
                            let _ = fs::create_dir_all(parent);
                        }
                        let gho = GhoGhostFile::from_replay_recording(&rec, stage_id, car_slot);
                        if let Err(err) = fs::write(&gho_path, gho.encode_gho()) {
                            eprintln!(
                                "Warning: failed to save PB ghost '{}': {err}",
                                gho_path.display()
                            );
                        }
                    }
                }
                let (is_pb, mode_banner) = self.menu.submit_finish_for_context(
                    &rig.stage_spec,
                    res.raw_time_s,
                    res.penalties_s,
                    res.split1_s,
                    res.split2_s,
                    &rig.sim.config.name,
                    Some(&rig.car_sgc),
                    Some(&rig.launching_profile_name),
                    saved_pb_replay_path,
                    rig.sim.damage(),
                    school_eval,
                    attempt_token,
                    practice_tainted,
                );
                if is_pb && let Some(b) = rig.session.banner.as_mut() {
                    b.title = "NEW PERSONAL BEST!".to_string();
                }
                if let (Some(note), Some(b)) = (mode_banner, rig.session.banner.as_mut()) {
                    b.subtitle = note;
                }
            }

            let wheel_surfs = wheel_surface_types(rig);
            let interior = rig.cam_mode.is_interior();
            let wheel_fx = build_wheel_effect_inputs(
                &rig.sim,
                self.scene.car_ini.as_ref(),
                self.scene.car_ground_offset_y,
            );
            let stage_results = if !self.stage_results_dismissed
                && let StagePhase::Finished(res) = &rig.session.phase
            {
                Some(self.menu.build_post_stage_results(
                    res,
                    &rig.stage_spec,
                    &rig.session.stage_name,
                    Some(&rig.launching_profile_name),
                ))
            } else {
                None
            };
            let school_prompt = self
                .school_tracker
                .as_ref()
                .map(SchoolTriggerSession::hud_objective_prompt);
            if let Some(renderer) = self.renderer.as_mut() {
                sync_renderer_to_sim_localized(
                    renderer,
                    rig,
                    None,
                    stage_results,
                    school_prompt,
                    &bindings,
                    Some(&self.menu),
                );
                renderer.update_effects(&wheel_fx, drive_dt);
                renderer.update_precipitation(
                    drive_dt,
                    phys_to_render(rig.sim.state.linear_vel_phys),
                );
                renderer.update_windscreen(
                    drive_dt,
                    WindscreenOverlayInput {
                        visible: rig.cam_mode.has_windscreen(),
                        precip_intensity: rig.weather_preset.precipitation_intensity,
                        is_snow: rig.weather_preset.kind.is_snow(),
                        speed_mps: rig.sim.state.forward_speed_mps,
                        water_depth_m: rig.sim.state.water_depth_m,
                        wiper_angle_rad: rig.sim.state.wiper_angle_rad,
                        wipers_active: rig.sim.state.wiper_active,
                        crack_damage: rig.sim.state.damage.windshield_damage,
                    },
                );
            }

            let mut needs_free_cam = false;
            if rig.cam_mode == DriveCameraMode::TracksideTv {
                let dist_m = rig.session.projection.distance_m;
                let tv = rig.tv_cam.evaluate(
                    dist_m,
                    rig.sim.state.cog_pos_phys,
                    rig.sim.state.linear_vel_phys,
                    drive_dt,
                );
                rig.smooth_cam_eye = tv.eye_render;
                rig.smooth_cam_target = tv.target_render;
                self.camera = Camera::look_at(tv.eye_render, tv.target_render, tv.fov_deg);
            } else if rig.cam_mode != DriveCameraMode::FreeFly {
                let aspect = self.width as f32 / self.height.max(1) as f32;
                self.camera = compute_chase_camera(
                    &rig.sim,
                    self.scene.car_ini.as_ref(),
                    self.scene.car_ground_offset_y,
                    aspect,
                    rig.cam_mode,
                    &mut rig.smooth_cam_eye,
                    &mut rig.smooth_cam_target,
                    drive_dt,
                );
            } else {
                needs_free_cam = true;
            }
            self.input_mgr.update_ffb(
                rig.sim.state.ffb_output,
                rig.sim.state.last_impact_impulse_ns,
            );
            let wiper_stroke = rig.sim.take_wiper_stroke();
            let (newly_detached_panels, newly_detached_count) = take_newly_detached_panels(
                &rig.sim.state.damage.panel_detached,
                &mut rig.prev_detached_panels,
            );
            let cam_vel_render = if let Some(prev) = self.prev_cam_eye
                && drive_dt > 1e-4
                && (self.camera.eye - prev).length_squared() < 400.0
            {
                (self.camera.eye - prev) / drive_dt
            } else {
                Vec3::ZERO
            };
            self.prev_cam_eye = Some(self.camera.eye);

            // Always deliver live telemetry and event baselines even when muted so unmuting
            // never ramps from stale state or replays already-broken prop/water edges.
            if let Some(audio) = rig.audio.as_mut() {
                audio.set_muted(rig.audio_muted);
                audio.set_vehicle_paused(false);
                audio.set_music_mode(MusicMode::Off);

                // Stereo trackside wall/bank early reflections (`RBR!0x004b1bc0`: "Reflection L"/"R").
                let probe_origin = rig.sim.state.cog_pos_phys + Vec3::Z * 0.9;
                let left_phys = (rig.sim.state.orientation_phys * Vec3::X).normalize_or(Vec3::X);
                let refl_l = rig
                    .stage_collision
                    .raycast_chassis_segment(
                        probe_origin,
                        probe_origin + left_phys * 14.0,
                        rig.sim.knocked_props(),
                    )
                    .map_or(0.0, |h| (1.0 - h.surface.t).clamp(0.0, 1.0));
                let refl_r = rig
                    .stage_collision
                    .raycast_chassis_segment(
                        probe_origin,
                        probe_origin - left_phys * 14.0,
                        rig.sim.knocked_props(),
                    )
                    .map_or(0.0, |h| (1.0 - h.surface.t).clamp(0.0, 1.0));

                // Trackside TV / Hero camera Doppler pitch ratio (`343 / (343 + v_radial)`).
                let doppler_ratio = if matches!(
                    rig.cam_mode,
                    DriveCameraMode::TracksideTv | DriveCameraMode::TracksideHero
                ) {
                    let car_pos_r = rig.sim.state.render_cog_pos();
                    let car_vel_r = phys_to_render(rig.sim.state.linear_vel_phys);
                    let to_car = car_pos_r - self.camera.eye;
                    let dist = to_car.length();
                    if dist > 0.5 {
                        let v_radial = (car_vel_r - cam_vel_render).dot(to_car / dist);
                        (343.0 / (343.0 + v_radial).max(200.0)).clamp(0.78, 1.28)
                    } else {
                        1.0
                    }
                } else {
                    1.0
                };
                audio.set_spatial_acoustics(refl_l, refl_r, doppler_ratio);

                let to_cam = self.camera.eye - rig.sim.state.render_cog_pos();
                let cam_dist_m = if interior { 0.5 } else { to_cam.length() };
                let cam_cone_deg = if interior || cam_dist_m <= 1e-3 {
                    0.0
                } else {
                    (to_cam / cam_dist_m)
                        .dot(rig.sim.state.render_forward().normalize_or(Vec3::Z))
                        .clamp(-1.0, 1.0)
                        .acos()
                        .to_degrees()
                };
                let cam_right = self.camera.right();
                let car_pos_r = rig.sim.state.render_cog_pos();
                let source_pan = if interior || cam_dist_m <= 1e-3 {
                    0.0
                } else {
                    ((car_pos_r - self.camera.eye) / cam_dist_m)
                        .dot(cam_right)
                        .clamp(-1.0, 1.0)
                };
                let car_fwd = rig.sim.state.render_forward().normalize_or(Vec3::NEG_Z);
                let car_up = rig
                    .sim
                    .state
                    .render_body_matrix()
                    .y_axis
                    .truncate()
                    .normalize_or(Vec3::Y);
                let car_right = car_up.cross(car_fwd).normalize_or(Vec3::X);
                let wheel_pans = AudioEngine::compute_wheel_pans(
                    car_pos_r.to_array(),
                    car_right.to_array(),
                    car_fwd.to_array(),
                    self.camera.eye.to_array(),
                    cam_right.to_array(),
                    interior,
                );
                // Crowd ambience swells near the start arch and finish gantry.
                let frac = rig.session.progress_01();
                let rem_m = rig.session.distance_to_finish_m();
                let crowd_lvl = if frac < 0.03 {
                    (1.0 - frac / 0.03) * 0.65
                } else if rem_m < 140.0 {
                    (1.0 - rem_m / 140.0) * 0.80
                } else {
                    0.08
                };
                let rain_lvl = if rig.weather_preset.kind.is_rain() {
                    rig.weather_preset.precipitation_intensity
                } else {
                    0.0
                };
                let wind_lvl = 0.22 + 0.50 * rig.weather_preset.precipitation_intensity;
                audio.set_environment_audio(rain_lvl, wind_lvl, crowd_lvl);
                audio.update_vehicle_spatial(
                    &rig.sim.state,
                    &inputs,
                    wheel_surfs,
                    interior,
                    cam_dist_m,
                    cam_cone_deg,
                    source_pan,
                    wheel_pans,
                );
                if let Some(moving_up) = wiper_stroke {
                    audio.trigger_wiper_stroke_for_view(moving_up, interior);
                }
                for &pi in &newly_detached_panels[..newly_detached_count] {
                    let pan = if pi.is_multiple_of(2) { -0.45 } else { 0.45 };
                    audio.trigger_impact(0.92, ImpactAudioKind::PanelDetach, pan);
                }
                audio.handle_stage_events(&events);
            }
            if let Some(telem) = rig.telemetry.as_mut() {
                telem.send_live(&rig.session, &rig.sim.state, &inputs, drive_dt);
            }

            if self.last_window_title.is_empty()
                || self.last_title_update.elapsed().as_millis() >= 100
            {
                let st = &rig.sim.state;
                let wiper_tag = if st.wiper_active { " | WIPERS" } else { "" };
                let tod_tag = if rig.night_dusk >= 0.80 {
                    " | NIGHT"
                } else if rig.night_dusk >= 0.35 {
                    " | DUSK"
                } else {
                    ""
                };
                let title = format!(
                    "RBR Native | {} | {} | {:3.0} km/h | G{} | {:4.0} RPM | [{}] | {}{}{} (B=Weather T=Time V=Wipers L=Lights)",
                    rig.sim.config.name,
                    format_stage_time(rig.session.total_time_s()),
                    st.speed_kmh,
                    st.gear_label(),
                    st.engine_rpm,
                    rig.cam_mode.label(),
                    rig.weather_preset.kind.label(),
                    tod_tag,
                    wiper_tag,
                );
                if let Some(w) = &self.window {
                    w.set_title(&title);
                }
                self.last_window_title = title;
                self.last_title_update = Instant::now();
            }
            if needs_free_cam {
                self.update_free_camera(drive_dt);
            }
        } else {
            self.update_free_camera(drive_dt);
        }
    }

    fn update_free_camera(&mut self, dt: f32) {
        let speed = if self.keys_down.contains(&KeyCode::ShiftLeft)
            || self.keys_down.contains(&KeyCode::ShiftRight)
        {
            45.0
        } else {
            14.0
        };
        self.camera.up = Vec3::Y;
        self.camera.near_plane = rbr_render::NEAR_PLANE;
        let fwd = self.camera.forward();
        let right = self.camera.right();
        let mut delta = Vec3::ZERO;
        if self.keys_down.contains(&KeyCode::KeyW) {
            delta += fwd;
        }
        if self.keys_down.contains(&KeyCode::KeyS) {
            delta -= fwd;
        }
        if self.keys_down.contains(&KeyCode::KeyD) {
            delta += right;
        }
        if self.keys_down.contains(&KeyCode::KeyA) {
            delta -= right;
        }
        if self.keys_down.contains(&KeyCode::KeyE) {
            delta += Vec3::Y;
        }
        if self.keys_down.contains(&KeyCode::KeyQ) {
            delta -= Vec3::Y;
        }
        if delta.length_squared() > 0.0 {
            self.camera.eye += delta.normalize() * speed * dt;
        }
    }

    /// Processes a physical keyboard event headlessly; returns `true` if the app should exit.
    fn handle_key_input_headless(
        &mut self,
        code: KeyCode,
        state: ElementState,
        repeat: bool,
    ) -> bool {
        match state {
            ElementState::Pressed => {
                if self.active_load.is_some() {
                    if !repeat && code == KeyCode::Escape {
                        self.play_ui_sfx(UiSfxKind::Back);
                        self.cancel_active_load();
                    }
                    return false;
                }
                if self.menu.open {
                    if repeat
                        && (self.menu.awaiting_rebind.is_some()
                            || matches!(
                                code,
                                KeyCode::Enter | KeyCode::Space | KeyCode::Escape | KeyCode::Tab
                            ))
                    {
                        return false;
                    }
                    let can_resume = self.rig.is_some() || self.replay_rig.is_some();
                    if let Some(kind) = menu_key_ui_sfx(code, self.menu.awaiting_rebind.is_some()) {
                        self.play_ui_sfx(kind);
                    }
                    let cmd = self.menu.handle_key(code, can_resume);
                    return self.execute_menu_command_headless(cmd);
                }

                // In-Stage Pause Menu modal keyboard navigation (`Esc`, arrows, `Enter`).
                if self.pause_menu_open {
                    if repeat
                        && matches!(
                            code,
                            KeyCode::Enter | KeyCode::Space | KeyCode::Escape | KeyCode::Tab
                        )
                    {
                        return false;
                    }
                    match code {
                        KeyCode::Escape => {
                            self.play_ui_sfx(UiSfxKind::Back);
                            self.pause_menu_open = false;
                            self.pause_menu_hovered = None;
                            self.keys_down.clear();
                            self.input_mgr.reset_steering_state();
                            self.last_frame = Instant::now();
                        }
                        KeyCode::ArrowUp | KeyCode::KeyW => {
                            self.play_ui_sfx(UiSfxKind::CursorUp);
                            self.pause_menu_selected = if self.pause_menu_selected == 0 {
                                PAUSE_MENU_ITEMS.len() - 1
                            } else {
                                self.pause_menu_selected - 1
                            };
                        }
                        KeyCode::ArrowDown | KeyCode::KeyS => {
                            self.play_ui_sfx(UiSfxKind::CursorDown);
                            self.pause_menu_selected =
                                (self.pause_menu_selected + 1) % PAUSE_MENU_ITEMS.len();
                        }
                        KeyCode::Enter | KeyCode::Space => {
                            self.play_ui_sfx(UiSfxKind::Confirm);
                            let choice = self.pause_menu_selected;
                            return self.activate_pause_menu_choice_headless(choice);
                        }
                        _ => {}
                    }
                    return false;
                }

                // Split-Wings In-Game Pacenote Editor modal keyboard intercept (`[O]` / `[Esc]`).
                if self.pacenote_editor.is_some() {
                    self.handle_pacenote_editor_key_headless(code, repeat);
                    return false;
                }

                // Post-Stage Results overlay shortcuts (`Enter` -> Menu / next stage, `R` -> Restart).
                if !repeat
                    && !self.stage_results_dismissed
                    && self
                        .rig
                        .as_ref()
                        .is_some_and(|r| matches!(r.session.phase, StagePhase::Finished(_)))
                {
                    match code {
                        KeyCode::Enter | KeyCode::Space => {
                            self.play_ui_sfx(UiSfxKind::Confirm);
                            self.stage_results_dismissed = true;
                            self.input_mgr.stop_ffb();
                            self.reset_mouse_drag();
                            self.menu.open = true;
                            self.keys_down.clear();
                            return false;
                        }
                        KeyCode::KeyR => {
                            self.play_ui_sfx(UiSfxKind::Confirm);
                            self.trigger_full_restart();
                            return false;
                        }
                        _ => {}
                    }
                }

                if !repeat && code == KeyCode::Escape {
                    if self.rig.is_some() {
                        self.play_ui_sfx(UiSfxKind::Back);
                        self.input_mgr.stop_ffb();
                        self.reset_mouse_drag();
                        self.pause_menu_open = true;
                        self.pause_menu_selected = 0;
                        self.pause_menu_hovered = None;
                        self.keys_down.clear();
                        return false;
                    }
                    if self.replay_rig.is_some() {
                        self.play_ui_sfx(UiSfxKind::Back);
                        self.input_mgr.stop_ffb();
                        self.reset_mouse_drag();
                        self.reset_replay_scrub_drag();
                        self.menu.open = true;
                        self.keys_down.clear();
                        return false;
                    }
                    return true;
                }
                if !repeat && code == KeyCode::Tab {
                    self.play_ui_sfx(UiSfxKind::Confirm);
                    self.input_mgr.stop_ffb();
                    self.reset_mouse_drag();
                    self.reset_replay_scrub_drag();
                    self.menu.open = true;
                    self.keys_down.clear();
                    return false;
                }

                // Replay playback keyboard controls
                if self.replay_rig.is_some() {
                    let cycle_cam_bound = !self
                        .input_mgr
                        .binding_name(BindAction::CycleCamera)
                        .trim()
                        .is_empty();
                    let is_replay_cycle_cam = if cycle_cam_bound {
                        self.input_mgr.matches_action(BindAction::CycleCamera, code)
                    } else {
                        code == KeyCode::KeyC
                    };
                    if !repeat && is_replay_cycle_cam {
                        if let Some(next_mode) = self.replay_rig.as_ref().map(|r| r.cam_mode.next())
                        {
                            self.set_replay_camera(next_mode);
                        }
                        return false;
                    }
                    match code {
                        KeyCode::ArrowRight => {
                            let target_t = self
                                .replay_rig
                                .as_ref()
                                .map_or(0.0, |r| r.player.time_s + 5.0);
                            self.seek_replay_to(target_t);
                            return false;
                        }
                        KeyCode::ArrowLeft => {
                            let target_t = self
                                .replay_rig
                                .as_ref()
                                .map_or(0.0, |r| r.player.time_s - 5.0);
                            self.seek_replay_to(target_t);
                            return false;
                        }
                        KeyCode::Comma => {
                            self.step_replay_frame(false);
                            return false;
                        }
                        KeyCode::Period => {
                            self.step_replay_frame(true);
                            return false;
                        }
                        KeyCode::Space if !repeat => {
                            if let Some(rrig) = self.replay_rig.as_mut() {
                                rrig.player.paused = !rrig.player.paused;
                            }
                            return false;
                        }
                        KeyCode::Equal | KeyCode::NumpadAdd if !repeat => {
                            if let Some(rrig) = self.replay_rig.as_mut() {
                                rrig.player.speed_scale =
                                    step_replay_speed(rrig.player.speed_scale, true);
                            }
                            return false;
                        }
                        KeyCode::Minus | KeyCode::NumpadSubtract if !repeat => {
                            if let Some(rrig) = self.replay_rig.as_mut() {
                                rrig.player.speed_scale =
                                    step_replay_speed(rrig.player.speed_scale, false);
                            }
                            return false;
                        }
                        KeyCode::KeyR if !repeat => {
                            if let Some(rrig) = self.replay_rig.as_mut() {
                                rrig.player.paused = false;
                            }
                            self.seek_replay_to(0.0);
                            return false;
                        }
                        KeyCode::KeyH if !repeat => {
                            if let Some(rrig) = self.replay_rig.as_mut() {
                                if !self.menu.hud_config.show_dash {
                                    self.menu.hud_config.show_dash = true;
                                    self.prev_applied_hud_config.show_dash = true;
                                    rrig.dash_mode = HudDashMode::Digidash;
                                    rrig.show_hud = true;
                                } else {
                                    let cur = if rrig.show_hud {
                                        rrig.dash_mode
                                    } else {
                                        HudDashMode::Off
                                    };
                                    rrig.dash_mode = match cur {
                                        HudDashMode::Digidash => HudDashMode::Minidash,
                                        HudDashMode::Minidash => HudDashMode::Off,
                                        HudDashMode::Off => HudDashMode::Digidash,
                                    };
                                    rrig.show_hud = rrig.dash_mode != HudDashMode::Off;
                                }
                            }
                            return false;
                        }
                        KeyCode::KeyU if !repeat => {
                            self.toggle_replay_clean_video();
                            return false;
                        }
                        KeyCode::KeyI if !repeat => {
                            if let Some(rrig) = self.replay_rig.as_mut() {
                                rrig.virtual_mirror_enabled = !rrig.virtual_mirror_enabled;
                                self.menu.hud_config.show_virtual_mirror =
                                    rrig.virtual_mirror_enabled;
                                self.prev_applied_hud_config.show_virtual_mirror =
                                    rrig.virtual_mirror_enabled;
                            }
                            return false;
                        }
                        KeyCode::KeyN if !repeat => {
                            if let Some(rrig) = self.replay_rig.as_mut() {
                                rrig.audio_muted = !rrig.audio_muted;
                                if let Some(audio) = rrig.audio.as_mut() {
                                    audio.set_muted(rrig.audio_muted);
                                }
                            }
                            return false;
                        }
                        _ => {}
                    }
                }

                if self.rig.is_some() {
                    // User-bound continuous held driving keys (`Throttle`, `Brake`, `SteerLeft`,
                    // `SteerRight`, `Handbrake`, `Clutch`, `IgnitionStarter`) MUST always enter
                    // `keys_down` and take precedence over `Digit1..4` and hardcoded hotkeys!
                    if self.input_mgr.is_bound_held_action(code) {
                        self.keys_down.insert(code);
                        return false;
                    }

                    if !repeat {
                        // Explicit user-rebindable discrete driving actions (`keybindings.ini`)
                        // take precedence over hardcoded fallback aliases and toggles.
                        if self.input_mgr.matches_action(BindAction::CallForHelp, code) {
                            self.trigger_call_for_help();
                            return false;
                        }
                        if self.input_mgr.matches_action(BindAction::CycleCamera, code) {
                            if let Some(rig) = self.rig.as_mut() {
                                rig.cam_mode = rig.cam_mode.next();
                                rig.smooth_cam_eye = Vec3::NAN;
                                rig.smooth_cam_target = Vec3::NAN;
                                self.prev_cam_eye = None;
                            }
                            return false;
                        }
                        if self.input_mgr.matches_action(BindAction::Headlights, code) {
                            if let Some(rig) = self.rig.as_mut() {
                                rig.sim.toggle_headlights();
                                rig.headlights_auto_night = false;
                                rig.headlights_auto_weather = false;
                            }
                            return false;
                        }
                        if self.input_mgr.matches_action(BindAction::Wipers, code) {
                            if let Some(rig) = self.rig.as_mut() {
                                rig.sim.toggle_wipers();
                            }
                            return false;
                        }
                        if self.input_mgr.matches_action(BindAction::SpareTyre, code) {
                            if let Some(rig) = self.rig.as_mut()
                                && matches!(rig.session.phase, StagePhase::Running)
                            {
                                match rig.sim.change_punctured_wheels() {
                                    Ok(changed) => {
                                        let ev = rig.session.apply_spare_tyre_change(changed);
                                        if let Some(audio) = rig.audio.as_mut() {
                                            audio.handle_stage_events(&[ev]);
                                        }
                                    }
                                    Err(msg) => {
                                        rig.session.show_notice(
                                            "TYRE CHANGE",
                                            msg,
                                            BannerKind::Warning,
                                        );
                                    }
                                }
                            }
                            return false;
                        }
                        if self.input_mgr.matches_action(BindAction::ShiftUp, code)
                            && let Some(rig) = self.rig.as_mut()
                            && rig.cam_mode != DriveCameraMode::FreeFly
                        {
                            rig.sim.shift_up();
                            return false;
                        }
                        if self.input_mgr.matches_action(BindAction::ShiftDown, code)
                            && let Some(rig) = self.rig.as_mut()
                            && rig.cam_mode != DriveCameraMode::FreeFly
                        {
                            rig.sim.shift_down();
                            return false;
                        }

                        // Secondary fallback discrete aliases (skipped if explicitly bound elsewhere).
                        if !self.input_mgr.is_any_bound_action(code) {
                            if code == KeyCode::Backspace {
                                self.trigger_call_for_help();
                                return false;
                            }
                            if code == KeyCode::PageUp
                                && let Some(rig) = self.rig.as_mut()
                                && rig.cam_mode != DriveCameraMode::FreeFly
                            {
                                rig.sim.shift_up();
                                return false;
                            }
                            if code == KeyCode::PageDown
                                && let Some(rig) = self.rig.as_mut()
                                && rig.cam_mode != DriveCameraMode::FreeFly
                            {
                                rig.sim.shift_down();
                                return false;
                            }
                            if code == KeyCode::KeyO {
                                let results_blocking = !self.stage_results_dismissed
                                    && self.rig.as_ref().is_some_and(|r| {
                                        matches!(r.session.phase, StagePhase::Finished(_))
                                    });
                                if !results_blocking && self.open_pacenote_editor() {
                                    self.play_ui_sfx(UiSfxKind::Confirm);
                                }
                                return false;
                            }
                            // Stage B Instant Sector Practice & Quick Rewind hotkeys (all guarded
                            // by `!self.input_mgr.is_any_bound_action(code)` so user rebinds win).
                            if code == KeyCode::KeyZ {
                                if self.trigger_quick_rewind() {
                                    self.play_ui_sfx(UiSfxKind::Back);
                                }
                                return false;
                            }
                            if code == KeyCode::BracketLeft {
                                if self.trigger_drop_checkpoint() {
                                    self.play_ui_sfx(UiSfxKind::Confirm);
                                }
                                return false;
                            }
                            if code == KeyCode::BracketRight {
                                if self.trigger_recall_checkpoint() {
                                    self.play_ui_sfx(UiSfxKind::Confirm);
                                }
                                return false;
                            }
                            if code == KeyCode::Digit7 {
                                if self.trigger_sector_jump(PracticeSector::Start) {
                                    self.play_ui_sfx(UiSfxKind::Confirm);
                                }
                                return false;
                            }
                            if code == KeyCode::Digit8 {
                                if self.trigger_sector_jump(PracticeSector::Split1) {
                                    self.play_ui_sfx(UiSfxKind::Confirm);
                                }
                                return false;
                            }
                            if code == KeyCode::Digit9 {
                                if self.trigger_sector_jump(PracticeSector::Split2) {
                                    self.play_ui_sfx(UiSfxKind::Confirm);
                                }
                                return false;
                            }
                            if code == KeyCode::KeyG {
                                self.menu.hud_config.show_telemetry_graph =
                                    !self.menu.hud_config.show_telemetry_graph;
                                self.prev_applied_hud_config.show_telemetry_graph =
                                    self.menu.hud_config.show_telemetry_graph;
                                if self.menu.hud_config.show_telemetry_graph
                                    && let Some(rig) = self.rig.as_mut()
                                {
                                    rig.refresh_telemetry_hud_snapshot();
                                }
                                return false;
                            }
                        }

                        match code {
                            KeyCode::KeyR => {
                                self.trigger_full_restart();
                                return false;
                            }
                            KeyCode::KeyM => {
                                if let Some(rig) = self.rig.as_mut() {
                                    rig.auto_shift = !rig.auto_shift;
                                }
                                return false;
                            }
                            KeyCode::KeyH => {
                                if let Some(rig) = self.rig.as_mut() {
                                    if !self.menu.hud_config.show_dash {
                                        self.menu.hud_config.show_dash = true;
                                        self.prev_applied_hud_config.show_dash = true;
                                        rig.dash_mode = HudDashMode::Digidash;
                                    } else {
                                        rig.dash_mode = rig.dash_mode.next();
                                    }
                                }
                                return false;
                            }
                            KeyCode::KeyI => {
                                if let Some(rig) = self.rig.as_mut() {
                                    rig.virtual_mirror_enabled = !rig.virtual_mirror_enabled;
                                    self.menu.hud_config.show_virtual_mirror =
                                        rig.virtual_mirror_enabled;
                                    self.prev_applied_hud_config.show_virtual_mirror =
                                        rig.virtual_mirror_enabled;
                                }
                                return false;
                            }
                            KeyCode::KeyT => {
                                if let Some(rig) = self.rig.as_mut() {
                                    let (next_night, mut next_lights, next_auto) =
                                        cycle_time_of_day(
                                            rig.night_dusk,
                                            rig.sim.state.headlights_on,
                                            rig.headlights_auto_night,
                                        );
                                    if !next_lights
                                        && weather_preset_wants_headlights(rig.weather_preset.kind)
                                    {
                                        next_lights = true;
                                        rig.headlights_auto_weather = true;
                                    }
                                    rig.night_dusk = next_night;
                                    rig.headlights_auto_night = next_auto;
                                    rig.sim.set_headlights(next_lights);
                                    if let Some(renderer) = self.renderer.as_mut() {
                                        renderer.set_night_dusk(rig.night_dusk);
                                    }
                                }
                                return false;
                            }
                            KeyCode::KeyB => {
                                if let Some(rig) = self.rig.as_mut() {
                                    let prev_kind = rig.weather_preset.kind;
                                    let next_kind = next_weather_preset_kind(prev_kind);
                                    // Use the chosen weather preset's own natural surface wetness
                                    // rather than forcing `--condition wet` into Clear weather.
                                    let preset = load_track_weather_preset(
                                        &self.cli.game_root,
                                        &rig.stage_spec,
                                        next_kind,
                                        0.0,
                                    );
                                    if let Some(renderer) = self.renderer.as_mut() {
                                        renderer.set_weather_preset(&preset);
                                    }
                                    rig.sim
                                        .set_wipers(preset.kind.is_rain() || preset.kind.is_snow());
                                    let (next_lights, next_auto_night, next_auto_weather) =
                                        update_weather_auto_headlights(
                                            prev_kind,
                                            preset.kind,
                                            rig.night_dusk,
                                            rig.sim.state.headlights_on,
                                            rig.headlights_auto_night,
                                            rig.headlights_auto_weather,
                                        );
                                    rig.headlights_auto_night = next_auto_night;
                                    rig.headlights_auto_weather = next_auto_weather;
                                    rig.sim.set_headlights(next_lights);
                                    let (road_wet, temp_off_k) =
                                        weather_physics_conditions(&preset);
                                    rig.sim.set_weather_conditions(road_wet, temp_off_k);
                                    rig.stage_collision.set_wet_weather_active(matches!(
                                        preset.kind,
                                        WeatherPresetKind::HeavyRain
                                    ));
                                    rig.weather_preset = preset;
                                }
                                return false;
                            }
                            KeyCode::KeyK => {
                                let clutch_key = short_key_label(
                                    self.input_mgr.binding_name(BindAction::Clutch),
                                );
                                let ign_key = short_key_label(
                                    self.input_mgr.binding_name(BindAction::IgnitionStarter),
                                );
                                if let Some(rig) = self.rig.as_mut() {
                                    rig.manual_clutch = !rig.manual_clutch;
                                    let title = if rig.manual_clutch {
                                        "MANUAL CLUTCH ON"
                                    } else {
                                        "AUTO CLUTCH ON"
                                    };
                                    if matches!(rig.session.phase, StagePhase::Running) {
                                        rig.session.show_notice(
                                            title,
                                            format!(
                                                "[{clutch_key}] CLUTCH  [{ign_key}] IGNITION  [1-6/0/`] H-SHIFTER"
                                            ),
                                            BannerKind::Split,
                                        );
                                    }
                                }
                                return false;
                            }
                            KeyCode::KeyN => {
                                if let Some(rig) = self.rig.as_mut() {
                                    rig.audio_muted = !rig.audio_muted;
                                    if let Some(audio) = rig.audio.as_mut() {
                                        audio.set_muted(rig.audio_muted);
                                    }
                                }
                                return false;
                            }
                            KeyCode::Backquote
                            | KeyCode::Numpad0
                            | KeyCode::Digit0
                            | KeyCode::Digit1
                            | KeyCode::Digit2
                            | KeyCode::Digit3
                            | KeyCode::Digit4
                            | KeyCode::Digit5
                            | KeyCode::Digit6
                            | KeyCode::Numpad1
                            | KeyCode::Numpad2
                            | KeyCode::Numpad3
                            | KeyCode::Numpad4
                            | KeyCode::Numpad5
                            | KeyCode::Numpad6 => {
                                if let Some(rig) = self.rig.as_mut()
                                    && !rig.auto_shift
                                    && rig.cam_mode != DriveCameraMode::FreeFly
                                {
                                    let gear_idx = match code {
                                        KeyCode::Backquote | KeyCode::Numpad0 => 0,
                                        KeyCode::Digit0 => 1,
                                        KeyCode::Digit1 | KeyCode::Numpad1 => 2,
                                        KeyCode::Digit2 | KeyCode::Numpad2 => 3,
                                        KeyCode::Digit3 | KeyCode::Numpad3 => 4,
                                        KeyCode::Digit4 | KeyCode::Numpad4 => 5,
                                        KeyCode::Digit5 | KeyCode::Numpad5 => 6,
                                        KeyCode::Digit6 | KeyCode::Numpad6 => 7,
                                        _ => 1,
                                    };
                                    rig.sim.select_gear(gear_idx);
                                    return false;
                                }
                            }
                            _ => {}
                        }
                    }
                }
                match code {
                    KeyCode::Digit1 => {
                        self.camera =
                            Camera::from_preset(CameraPreset::Start, self.scene.start_pose);
                    }
                    KeyCode::Digit2 => {
                        self.camera =
                            Camera::from_preset(CameraPreset::Chase, self.scene.start_pose);
                    }
                    KeyCode::Digit3 => {
                        self.camera =
                            Camera::from_preset(CameraPreset::Overview, self.scene.start_pose);
                    }
                    KeyCode::Digit4 => {
                        self.camera =
                            Camera::from_preset(CameraPreset::Car, self.scene.start_pose);
                    }
                    _ => {
                        self.keys_down.insert(code);
                    }
                }
            }
            ElementState::Released => {
                self.keys_down.remove(&code);
            }
        }
        false
    }
}

impl ApplicationHandler for ViewerApp {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.window.is_some() {
            return;
        }
        let title =
            "RBR Native Rally Simulator (Tab: Stage/Car Launcher, WASD/Pad drive, F recover, R restart, C cam)";
        let attrs = Window::default_attributes()
            .with_title(title)
            .with_inner_size(PhysicalSize::new(self.width, self.height));
        let window = Arc::new(
            event_loop
                .create_window(attrs)
                .expect("create viewer window"),
        );

        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor::default());
        let surface = instance
            .create_surface(Arc::clone(&window))
            .expect("create wgpu surface");
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: Some(&surface),
            force_fallback_adapter: false,
        }))
        .expect("request GPU adapter");

        let (device, queue, supports_bc) = request_device(&adapter).expect("request GPU device");
        let caps = surface.get_capabilities(&adapter);
        let format = caps
            .formats
            .iter()
            .copied()
            .find(wgpu::TextureFormat::is_srgb)
            .unwrap_or(caps.formats[0]);

        let max_dim = device.limits().max_texture_dimension_2d;
        let size = window.inner_size();
        let initial_action = self
            .surface_lifecycle
            .on_resize(size.width, size.height, max_dim);
        let (cfg_w, cfg_h) = match initial_action {
            SurfaceLifecycleAction::Configure { width, height } => {
                self.width = width;
                self.height = height;
                (width, height)
            }
            SurfaceLifecycleAction::Suspend => (self.width.max(1), self.height.max(1)),
        };
        let surface_config = wgpu::SurfaceConfiguration {
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            format,
            width: cfg_w,
            height: cfg_h,
            present_mode: wgpu::PresentMode::AutoVsync,
            alpha_mode: caps.alpha_modes[0],
            view_formats: vec![],
            desired_maximum_frame_latency: 2,
        };
        if matches!(initial_action, SurfaceLifecycleAction::Configure { .. }) {
            surface.configure(&device, &surface_config);
        }

        let adapter_name = format!(
            "{} ({:?})",
            adapter.get_info().name,
            adapter.get_info().backend
        );
        let msaa_samples = if self.cli.msaa_samples >= 4 && adapter_supports_hdr_msaa_4x(&adapter) {
            4
        } else {
            1
        };
        let mut renderer = Renderer::from_device(
            device,
            queue,
            supports_bc,
            adapter_name,
            RendererConfig {
                color_format: format,
                msaa_samples,
                bloom_enabled: self.cli.bloom_enabled,
            },
            &self.scene,
        )
        .expect("init renderer");

        renderer.set_ui_locale(self.menu.build_ui_locale_labels());
        if let Some(rig) = &self.rig {
            sync_renderer_to_sim_localized(
                &mut renderer,
                rig,
                None,
                None,
                None,
                self.input_mgr.bindings(),
                Some(&self.menu),
            );
        }
        if let Some(load) = &self.active_load {
            renderer.set_hud(None);
            renderer.set_menu(None);
            renderer.set_loading(Some(load.to_overlay_state()));
        } else if self.menu.open {
            renderer.set_hud(None);
            renderer.set_menu(Some(self.menu.to_overlay_state()));
        }

        if self.surface_lifecycle.should_render() {
            window.request_redraw();
        }
        self.window = Some(window);
        self.surface = Some(surface);
        self.surface_config = Some(surface_config);
        self.renderer = Some(renderer);
        self.scene.release_uploaded_buffers();
        self.last_frame = Instant::now();
    }

    fn window_event(
        &mut self,
        event_loop: &ActiveEventLoop,
        _window_id: WindowId,
        event: WindowEvent,
    ) {
        match event {
            WindowEvent::CloseRequested => {
                if let Some(load) = &self.active_load {
                    load.cancel.store(true, Ordering::Relaxed);
                }
                self.input_mgr.stop_ffb();
                event_loop.exit();
            }
            WindowEvent::Focused(focused) => {
                self.handle_window_focus_headless(focused);
            }
            WindowEvent::Resized(new_size) => {
                let max_dim = self
                    .renderer
                    .as_ref()
                    .map_or(8192, |r| r.device().limits().max_texture_dimension_2d);
                match self
                    .surface_lifecycle
                    .on_resize(new_size.width, new_size.height, max_dim)
                {
                    SurfaceLifecycleAction::Configure { width, height } => {
                        self.width = width;
                        self.height = height;
                        if let (Some(surface), Some(cfg), Some(renderer)) = (
                            self.surface.as_ref(),
                            self.surface_config.as_mut(),
                            self.renderer.as_ref(),
                        ) {
                            cfg.width = width;
                            cfg.height = height;
                            surface.configure(renderer.device(), cfg);
                        }
                        self.last_frame = Instant::now();
                        if let Some(w) = &self.window {
                            w.request_redraw();
                        }
                    }
                    SurfaceLifecycleAction::Suspend => {
                        self.input_mgr.stop_ffb();
                    }
                }
            }
            WindowEvent::KeyboardInput { event, .. } => {
                if let PhysicalKey::Code(code) = event.physical_key
                    && self.handle_key_input_headless(code, event.state, event.repeat)
                {
                    self.input_mgr.stop_ffb();
                    event_loop.exit();
                }
            }
            WindowEvent::MouseInput {
                state,
                button: MouseButton::Left,
                ..
            } => {
                if self.active_load.is_some() {
                    self.reset_turntable_drag();
                    self.reset_replay_scrub_drag();
                    return;
                }
                if state == ElementState::Released {
                    self.reset_turntable_drag();
                    self.handle_replay_mouse_release_headless();
                }
                if state == ElementState::Pressed {
                    let (mx, my) = self.mouse_pos;
                    if self.menu.open {
                        let overlay = self.menu.to_overlay_state();
                        if menu_hit_test((self.width, self.height), (mx, my), &overlay)
                            == MenuHit::CarPreview
                        {
                            self.turntable_dragging = true;
                            self.turntable_last_cursor = Some((f64::from(mx), f64::from(my)));
                            self.menu.hovered_car_preview = true;
                            return;
                        }
                        let can_resume = self.rig.is_some() || self.replay_rig.is_some();
                        let (cmd, hit) = self.menu.handle_mouse_click(
                            (self.width, self.height),
                            mx,
                            my,
                            can_resume,
                        );
                        if hit {
                            self.play_ui_sfx(UiSfxKind::Confirm);
                        }
                        self.execute_menu_command(cmd, event_loop);
                        return;
                    }
                    if self.pause_menu_open {
                        if let Some(idx) = pause_menu_hit_test(
                            (self.width, self.height),
                            (mx, my),
                            PAUSE_MENU_ITEMS.len(),
                        ) {
                            self.play_ui_sfx(UiSfxKind::Confirm);
                            self.pause_menu_selected = idx;
                            self.activate_pause_menu_choice(idx, event_loop);
                        }
                        return;
                    }
                    if self.pacenote_editor.is_some()
                        && self.handle_pacenote_editor_mouse_press_headless(mx, my)
                    {
                        return;
                    }
                    if self.replay_rig.is_some() && self.handle_replay_mouse_press_headless() {
                        return;
                    }
                }
                self.mouse_dragging = state == ElementState::Pressed;
                if !self.mouse_dragging {
                    self.last_cursor = None;
                }
            }
            WindowEvent::MouseInput {
                state: ElementState::Pressed,
                button: MouseButton::Right,
                ..
            } => {
                if self.active_load.is_none() && self.menu.open {
                    let overlay = self.menu.to_overlay_state();
                    if menu_hit_test((self.width, self.height), self.mouse_pos, &overlay)
                        == MenuHit::CarPreview
                    {
                        self.turntable_orbit.reset();
                    }
                }
            }
            WindowEvent::MouseWheel { delta, .. } => {
                if self.active_load.is_some() {
                    return;
                }
                if self.menu.open {
                    let scale_factor = self.window.as_ref().map_or(1.0, |w| w.scale_factor());
                    self.handle_mouse_wheel_headless(delta, scale_factor);
                } else if self.pacenote_editor.is_some() {
                    let scale_factor = self.window.as_ref().map_or(1.0, |w| w.scale_factor());
                    self.handle_pacenote_editor_mouse_wheel_headless(delta, scale_factor);
                }
            }
            WindowEvent::CursorMoved { position, .. } => {
                let mx = position.x as f32;
                let my = position.y as f32;
                self.mouse_pos = (mx, my);
                if self.active_load.is_some() {
                    return;
                }
                if self.menu.open {
                    if self.turntable_dragging {
                        if let Some((lx, ly)) = self.turntable_last_cursor {
                            let scale_factor =
                                self.window.as_ref().map_or(1.0, |w| w.scale_factor());
                            self.turntable_orbit.apply_drag_delta(
                                position.x - lx,
                                position.y - ly,
                                scale_factor,
                            );
                        }
                        self.turntable_last_cursor = Some((position.x, position.y));
                        self.menu.hovered_car_preview = true;
                        return;
                    }
                    self.menu.handle_mouse_move((self.width, self.height), mx, my);
                    return;
                }
                if self.pause_menu_open {
                    self.pause_menu_hovered = pause_menu_hit_test(
                        (self.width, self.height),
                        (mx, my),
                        PAUSE_MENU_ITEMS.len(),
                    );
                    if let Some(idx) = self.pause_menu_hovered {
                        self.pause_menu_selected = idx;
                    }
                    return;
                }
                if self.pacenote_editor.is_some()
                    && self.handle_pacenote_editor_mouse_move_headless(mx, my)
                {
                    return;
                }
                if self.replay_rig.is_some() && self.handle_replay_mouse_move_headless(mx, my) {
                    return;
                }
                if self.mouse_dragging && !self.is_driving_controls_active() {
                    if let Some((lx, ly)) = self.last_cursor {
                        let scale_factor = self.window.as_ref().map_or(1.0, |w| w.scale_factor());
                        self.apply_free_cam_drag_delta(
                            position.x - lx,
                            position.y - ly,
                            scale_factor,
                        );
                    }
                    self.last_cursor = Some((position.x, position.y));
                }
            }
            WindowEvent::RedrawRequested => {
                if !self.surface_lifecycle.should_render() {
                    return;
                }
                let now = Instant::now();
                let dt = (now - self.last_frame).as_secs_f32().clamp(0.0, 0.1);
                self.last_frame = now;
                self.update_frame(dt);

                let inner_size = self.window.as_ref().map_or(
                    PhysicalSize::new(self.width, self.height),
                    |w| w.inner_size(),
                );
                if let (Some(surface), Some(cfg), Some(renderer)) = (
                    self.surface.as_ref(),
                    self.surface_config.as_mut(),
                    self.renderer.as_mut(),
                ) {
                    let max_dim = renderer.device().limits().max_texture_dimension_2d;
                    match surface.get_current_texture() {
                        Ok(frame) => {
                            let suboptimal = frame.suboptimal;
                            let view = frame
                                .texture
                                .create_view(&wgpu::TextureViewDescriptor::default());
                            renderer.render_to_view(&view, cfg.width, cfg.height, &self.camera);
                            frame.present();
                            if suboptimal
                                && let SurfaceLifecycleAction::Configure { width, height } = self
                                    .surface_lifecycle
                                    .on_resize(inner_size.width, inner_size.height, max_dim)
                            {
                                self.width = width;
                                self.height = height;
                                cfg.width = width;
                                cfg.height = height;
                                surface.configure(renderer.device(), cfg);
                            }
                        }
                        Err(err) => {
                            match self.surface_lifecycle.on_surface_result(
                                Err(&err),
                                inner_size.width,
                                inner_size.height,
                                max_dim,
                            ) {
                                SurfaceAcquireOutcome::ExitApp => {
                                    eprintln!("Fatal wgpu surface OutOfMemory; exiting cleanly.");
                                    self.input_mgr.stop_ffb();
                                    event_loop.exit();
                                    return;
                                }
                                SurfaceAcquireOutcome::Reconfigure { width, height } => {
                                    self.width = width;
                                    self.height = height;
                                    cfg.width = width;
                                    cfg.height = height;
                                    surface.configure(renderer.device(), cfg);
                                }
                                SurfaceAcquireOutcome::Suspend => {
                                    self.input_mgr.stop_ffb();
                                    return;
                                }
                                SurfaceAcquireOutcome::SkipFrame => {
                                    eprintln!("Warning: wgpu surface acquire skipped ({err:?})");
                                }
                                SurfaceAcquireOutcome::Render { .. } => {}
                            }
                        }
                    }
                }
                if self.surface_lifecycle.should_render()
                    && let Some(w) = &self.window
                {
                    w.request_redraw();
                }
            }
            _ => {}
        }
    }
}

/// Cycles Daylight (`0.0`) -> Dusk (`0.62`) -> Night (`0.94`) -> Daylight (`0.0`), automatically
/// enabling headlights when transitioning into darkness and turning them back off on return to
/// daylight unless the driver toggled headlights manually (`L`) or wet/storm weather required them.
fn cycle_time_of_day(
    night_dusk: f32,
    headlights_on: bool,
    headlights_auto_night: bool,
) -> (f32, bool, bool) {
    let next_night = if night_dusk < 0.30 {
        0.62
    } else if night_dusk < 0.80 {
        0.94
    } else {
        0.0
    };
    let (next_lights, next_auto) = if night_dusk < 0.45 && next_night >= 0.45 {
        if headlights_on {
            (true, headlights_auto_night)
        } else {
            (true, true)
        }
    } else if night_dusk >= 0.45 && next_night < 0.45 {
        if headlights_auto_night {
            (false, false)
        } else {
            (headlights_on, false)
        }
    } else {
        (headlights_on, headlights_auto_night)
    };
    (next_night, next_lights, next_auto)
}

#[cfg(test)]
mod tests {
    use super::{DriveCameraMode, cycle_time_of_day, resolve_rearview_mirror_flags};

    #[test]
    fn disabling_virtual_mirror_keeps_physical_cockpit_mirror_rtt_active() {
        // Cockpit & Backseat: disabling virtual overlay still renders RTT for physical 3D mirror.
        assert_eq!(
            resolve_rearview_mirror_flags(DriveCameraMode::Cockpit, true),
            (true, true)
        );
        assert_eq!(
            resolve_rearview_mirror_flags(DriveCameraMode::Cockpit, false),
            (true, false)
        );
        assert_eq!(
            resolve_rearview_mirror_flags(DriveCameraMode::Backseat, false),
            (true, false)
        );

        // Bonnet / Bumper: virtual mirror toggles RTT cleanly since no 3D cabin mirror is visible.
        assert_eq!(
            resolve_rearview_mirror_flags(DriveCameraMode::Bonnet, true),
            (true, true)
        );
        assert_eq!(
            resolve_rearview_mirror_flags(DriveCameraMode::Bonnet, false),
            (false, false)
        );
        assert_eq!(
            resolve_rearview_mirror_flags(DriveCameraMode::Bumper, false),
            (false, false)
        );

        // Exterior chase / TV cameras: neither virtual overlay nor physical cockpit mirror needed.
        assert_eq!(
            resolve_rearview_mirror_flags(DriveCameraMode::Chase, true),
            (false, false)
        );
        assert_eq!(
            resolve_rearview_mirror_flags(DriveCameraMode::TracksideTv, true),
            (false, false)
        );
    }

    #[test]
    fn time_of_day_cycle_turns_auto_headlights_back_off_in_daylight() {
        // Daylight (off) -> Dusk (auto on) -> Night (auto on) -> Daylight (off)
        let (t, on, auto) = cycle_time_of_day(0.0, false, false);
        assert!(t > 0.5 && t < 0.8 && on && auto);
        let (t, on, auto) = cycle_time_of_day(t, on, auto);
        assert!(t > 0.85 && on && auto);
        let (t, on, auto) = cycle_time_of_day(t, on, auto);
        assert_eq!(t, 0.0);
        assert!(!on && !auto);

        // Manual headlights turned on in daylight stay on through the full cycle.
        let (t, on, auto) = cycle_time_of_day(0.0, true, false);
        assert!(on && !auto);
        let (t, on, auto) = cycle_time_of_day(t, on, auto);
        assert!(on && !auto);
        let (t, on, auto) = cycle_time_of_day(t, on, auto);
        assert_eq!(t, 0.0);
        assert!(on && !auto);
    }

    #[test]
    fn keybinding_roundtrip_and_live_rebind_matching() {
        use crate::input::{InputManager, key_code_name, parse_key_code};
        use rbr_formats::profile::{BindAction, ControlBindings};
        use winit::keyboard::KeyCode;

        for code in [
            KeyCode::KeyW,
            KeyCode::KeyP,
            KeyCode::Space,
            KeyCode::ShiftLeft,
            KeyCode::ArrowUp,
            KeyCode::BracketRight,
        ] {
            let name = key_code_name(code);
            assert_eq!(parse_key_code(&name), Some(code), "roundtrip failed for {name}");
        }

        let mut mgr = InputManager::new(false);
        let mut binds = ControlBindings::default();
        binds.set(BindAction::CallForHelp, key_code_name(KeyCode::KeyU));
        binds.set(BindAction::ShiftUp, key_code_name(KeyCode::KeyO));
        mgr.set_bindings(binds);

        assert!(mgr.matches_action(BindAction::CallForHelp, KeyCode::KeyU));
        assert!(!mgr.matches_action(BindAction::CallForHelp, KeyCode::KeyF));
        assert!(mgr.matches_action(BindAction::ShiftUp, KeyCode::KeyO));
    }

    fn test_cli_args(game_root: std::path::PathBuf) -> super::CliArgs {
        super::CliArgs {
            game_root,
            stage: None,
            car: None,
            physics: None,
            setup_path: None,
            tyre: None,
            condition: "dry".to_string(),
            condition_explicit: false,
            wet_water_override: None,
            weather: None,
            night_dusk: 0.0,
            camera: super::CameraPreset::Start,
            tv_cam: false,
            drive: false,
            free_cam: false,
            open_menu: false,
            menu_tab: None,
            drive_test_secs: None,
            record_replay: None,
            replay_path: None,
            ghost_path: None,
            verify_determinism: false,
            saves_dir: std::path::PathBuf::from("out/saves"),
            no_audio: true,
            no_hud: true,
            no_countdown: true,
            telemetry_udp: None,
            list_inputs: false,
            width: 1280,
            height: 720,
            msaa_samples: 4,
            bloom_enabled: true,
            screenshot: None,
        }
    }

    #[test]
    fn rpl_ghost_launch_preserves_wet_water_override_parity() {
        use rbr_formats::ini::WeatherPresetKind;
        use rbr_formats::replay::{
            ReplayHeader, ReplayRecording, RplControlFrame, RplInputRecorder, RplReplayFile,
        };

        let make_rpl = |wetness_mode: u32, rbrx_override: Option<bool>| -> RplReplayFile {
            let mut rec = RplInputRecorder::new();
            rec.push_frame(
                RplControlFrame {
                    steer: 0.0,
                    throttle: 0.8,
                    brake: 0.0,
                    handbrake: 0.0,
                    clutch: 0.0,
                    flags: 0,
                    aux_flags: 0,
                    misc_byte: 0,
                    direct_gear: 0,
                },
                [0.0, 0.0, 0.0],
            );
            let mut rpl = rec.finish("test_stage", 20, 0, 0, 0, 300, None);
            rpl.set_wetness_mode(wetness_mode);
            if let Some(ov) = rbrx_override {
                rpl.set_wet_water_override(ov);
            }
            RplReplayFile::parse(&rpl.encode_v8()).expect("encode/parse v8 rpl")
        };

        let base_rec = || ReplayRecording {
            header: ReplayHeader {
                stage_spec: "Maps/track-20_N".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 0.0,
                penalties_s: 0.0,
                sample_hz: 60.0,
            },
            frames: Vec::new(),
        };

        let cases = [
            // (wetness_mode, rbrx, cli_cond_explicit, cli_cond, cli_weather, expected_cond, expected_wet_water)
            (0, Some(true), false, "dry", None, "dry", true),
            (2, Some(false), false, "dry", None, "wet", false),
            (2, None, false, "dry", None, "wet", true),
            (1, None, false, "dry", None, "damp", false),
            (0, None, false, "dry", None, "dry", false),
            (0, Some(true), true, "dry", None, "dry", false),
            (0, None, false, "dry", Some(WeatherPresetKind::HeavyRain), "dry", true),
            (2, Some(false), false, "dry", Some(WeatherPresetKind::Clear), "wet", true),
        ];

        for (wet_mode, rbrx, cond_exp, cli_cond, cli_weather, exp_cond, exp_wet) in cases {
            let rpl = make_rpl(wet_mode, rbrx);
            let mut cli = test_cli_args(std::path::PathBuf::from("out/rbr_game"));
            cli.condition = cli_cond.to_string();
            cli.condition_explicit = cond_exp;
            cli.weather = cli_weather;

            let ghost_cond = super::resolve_rpl_condition(&cli, &rpl);
            let ghost_wet = super::resolve_rpl_wet_water(&cli, &rpl);
            assert_eq!(ghost_cond, exp_cond);
            assert_eq!(ghost_wet, exp_wet);

            let cmd = super::build_rpl_ghost_drive_command(
                &cli,
                &rpl,
                base_rec(),
                "Cars/XSARA/XSARA.sgc".to_string(),
                true,
                None,
            );
            let super::MenuCommand::LaunchDrive {
                stage_spec,
                car_sgc,
                condition,
                wet_water_override,
                countdown,
                ghost_replay,
                ..
            } = cmd
            else {
                panic!("expected MenuCommand::LaunchDrive");
            };
            let next_cli = super::apply_launch_drive_to_cli(
                &cli,
                stage_spec,
                car_sgc,
                condition,
                wet_water_override,
                countdown,
                ghost_replay,
            );
            assert_eq!(next_cli.condition, ghost_cond);
            assert_eq!(next_cli.wet_water_override, Some(ghost_wet));

            let weather_preset = super::resolve_stage_weather_preset(
                &next_cli.game_root,
                "Maps/track-20_N",
                next_cli.weather,
                &next_cli.condition,
                false,
            );
            assert_eq!(
                super::resolve_drive_wet_water(&next_cli, &weather_preset),
                ghost_wet,
                "player and ghost wet-water state diverged for case ({wet_mode}, {rbrx:?}, {cond_exp}, {cli_cond}, {cli_weather:?})"
            );
        }

        // Shipped-stage collision check: dry + RBRX(true) must activate all 25 water volumes
        // on Maps/track-20_N for BOTH ghost and player, and wet + RBRX(false) must keep 9.
        let game_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../out/rbr_game");
        if game_root.join("Maps/track-20_N.col").exists() {
            let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&game_root).expect("open vfs");
            let surfaces = rbr_physics::SurfaceDatabase::load_from_vfs(&vfs).expect("load surfaces");
            let stage_base = super::resolve_stage_base(&game_root, "Maps/track-20_N");
            for (wet_mode, rbrx, expected_volumes) in [
                (0u32, Some(true), 25usize),
                (2u32, Some(false), 9usize),
                (0u32, None, 9usize),
                (2u32, None, 25usize),
            ] {
                let rpl = make_rpl(wet_mode, rbrx);
                let cli = test_cli_args(game_root.clone());
                let ghost_cond = super::resolve_rpl_condition(&cli, &rpl);
                let ghost_wet = super::resolve_rpl_wet_water(&cli, &rpl);
                let mut ghost_col = rbr_physics::StageCollision::load_stage(
                    &stage_base,
                    ghost_cond,
                    "new",
                    surfaces.clone(),
                )
                .expect("load ghost stage collision");
                ghost_col.set_wet_weather_active(ghost_wet);

                let cmd = super::build_rpl_ghost_drive_command(
                    &cli,
                    &rpl,
                    base_rec(),
                    "Cars/XSARA/XSARA.sgc".to_string(),
                    true,
                    None,
                );
                let super::MenuCommand::LaunchDrive {
                    stage_spec,
                    car_sgc,
                    condition,
                    wet_water_override,
                    countdown,
                    ghost_replay,
                    ..
                } = cmd
                else {
                    panic!("expected MenuCommand::LaunchDrive");
                };
                let next_cli = super::apply_launch_drive_to_cli(
                    &cli,
                    stage_spec,
                    car_sgc,
                    condition,
                    wet_water_override,
                    countdown,
                    ghost_replay,
                );
                let weather_preset = super::resolve_stage_weather_preset(
                    &next_cli.game_root,
                    "Maps/track-20_N",
                    next_cli.weather,
                    &next_cli.condition,
                    false,
                );
                let mut player_col = rbr_physics::StageCollision::load_stage(
                    &stage_base,
                    &next_cli.condition,
                    "new",
                    surfaces.clone(),
                )
                .expect("load player stage collision");
                player_col.set_wet_weather_active(super::resolve_drive_wet_water(
                    &next_cli,
                    &weather_preset,
                ));

                assert_eq!(ghost_col.wet_weather_active(), player_col.wet_weather_active());
                assert_eq!(ghost_col.water_volume_count(), expected_volumes);
                assert_eq!(player_col.water_volume_count(), expected_volumes);
            }
        }
    }

    #[test]
    fn garage_identity_gating_and_no_quantize_on_reload() {
        let game_root = std::path::PathBuf::from("../../out/rbr_game");
        if !game_root
            .join("Physics/Abarth Grande Punto S2000/common.lsp")
            .is_file()
        {
            return;
        }
        let saves_dir = std::env::temp_dir().join(format!(
            "rbr_test_garage_saves_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&saves_dir);
        let mut menu = crate::menu::LauncherMenu::new(
            &game_root,
            saves_dir.clone(),
            None,
            None,
            "gravel",
            false,
            true,
        );
        let Some(abarth_idx) = menu.catalog.cars.iter().position(|c| {
            c.display_name.contains("Grande Punto")
                || c.folder_name.to_ascii_lowercase().contains("punto")
        }) else {
            return;
        };
        menu.selected_car = abarth_idx;
        menu.setup_car_key.clear();
        menu.reload_setup_for_selected_car();
        let id = menu
            .selected_setup_identity()
            .expect("selected setup identity");
        assert!(
            id.0.contains("Punto") || id.0.contains("Abarth"),
            "unexpected pack identity: {:?}",
            id
        );
        assert_ne!(id.0, "Audi 200 quattro GrpA");

        // Write a sparse setup to the Garage save slot, press [L] to load it, and confirm
        // inherited WheelAxisInclination matches cold load verbatim (no step-grid quantization)!
        let sparse_txt = r#"(("CarSetup" SpringDamperLF (":-D" DampingBump 7000)))"#;
        let save_path = menu.saved_setup_path();
        if let Some(parent) = save_path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        std::fs::write(&save_path, sparse_txt).expect("write sparse setup");
        menu.active_tab = rbr_render::MenuTab::Garage;
        let _ = menu.handle_key(winit::keyboard::KeyCode::KeyL, false);

        let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&game_root).unwrap();
        let (_, src) = rbr_physics::resolve_physics_for_car(
            &game_root,
            Some(&menu.catalog.cars[abarth_idx].sgc_rel_path),
            None,
        )
        .unwrap();
        let surf_stem = menu.setup_surface.clone();
        let surf_enum = match surf_stem.as_str() {
            "tarmac" => rbr_physics::StageSurface::Tarmac,
            "snow" => rbr_physics::StageSurface::Snow,
            _ => rbr_physics::StageSurface::Gravel,
        };
        let load_lsp = |f: &str| {
            rbr_formats::lsp::LspDocument::parse_bytes(&src.read_file(&vfs, f).unwrap()).unwrap()
        };
        let cold = rbr_physics::CarPhysicsConfig::from_documents(
            id.0.clone(),
            surf_enum,
            &load_lsp("common.lsp"),
            &load_lsp(&format!("{surf_stem}.lsp")),
            Some(&load_lsp(&format!("r_{surf_stem}.lsp"))),
            Some(&rbr_formats::lsp::LspDocument::parse_str(sparse_txt).unwrap()),
        )
        .unwrap();
        let incl = menu.setup_doc.corners[0].wheel_axis_inclination;
        assert!(
            (incl - cold.wheels[0].strut.wheel_axis_inclination).abs() < 1e-6,
            "Garage [L] must match cold WheelAxisInclination without quantization ({incl} vs {})",
            cold.wheels[0].strut.wheel_axis_inclination
        );
        assert!(
            (menu.setup_doc.corners[0].damping_bump_high_speed - cold.wheels[0].damp_bump_hs).abs()
                < 1e-3
        );
        // Sparse import omits bumpstops, so materialized Garage setup preserves inheritance (`None`)
        // instead of turning per-wheel defaults into an explicit axle triplet, AND seeds row 13's
        // display & first edit from the post-import inherited values (265k/20k/20k, not stock 270k).
        assert_eq!(menu.setup_doc.bumpstop_stiffness_front_ngp, None);
        assert_eq!(menu.setup_doc.bumpstop_damping_bump_front_ngp, None);
        assert_eq!(menu.setup_doc.bumpstop_damping_rebound_front_ngp, None);
        assert!(
            (menu.setup_front_bumpstop_fallback.0 - cold.wheels[0].bumpstop_stiffness).abs() < 1.0,
            "Garage post-import fallback K ({}) must match inherited cold K ({})",
            menu.setup_front_bumpstop_fallback.0,
            cold.wheels[0].bumpstop_stiffness
        );
        assert!(
            (menu.setup_front_bumpstop_fallback.1 - cold.wheels[0].bumpstop_damping).abs() < 1.0,
            "Garage post-import fallback Cb ({}) must match inherited cold Cb ({})",
            menu.setup_front_bumpstop_fallback.1,
            cold.wheels[0].bumpstop_damping
        );
        let mut live_check = cold.clone();
        live_check.apply_setup(&menu.setup_doc);
        assert!((live_check.wheels[0].bumpstop_stiffness - cold.wheels[0].bumpstop_stiffness).abs() < 1e-3);
        assert!((live_check.wheels[1].bumpstop_stiffness - cold.wheels[1].bumpstop_stiffness).abs() < 1e-3);

        // First right nudge on Row 13 must step from post-import inherited 265k/20k/20k -> 267.5k/20k/20k!
        menu.selected_setup_row = 13;
        let _ = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
        assert_eq!(
            menu.setup_doc.bumpstop_stiffness_front_ngp,
            Some(cold.wheels[0].bumpstop_stiffness + menu.setup_ranges.bumpstop_stiffness_front.step)
        );
        assert_eq!(
            menu.setup_doc.bumpstop_damping_bump_front_ngp,
            Some(cold.wheels[0].bumpstop_damping)
        );
        assert_eq!(
            menu.setup_doc.bumpstop_damping_rebound_front_ngp,
            Some(cold.wheels[0].bumpstop_damping * cold.wheels[0].bumpstop_rebound_scale)
        );

        // Round 7 Finding #4: missing `DriveOptions` disables NGP bumpstop editing & saving so
        // Garage cannot emit an unapplicable override.
        let no_drv_opts = rbr_formats::lsp::LspDocument::parse_str(
            r#"(("CarSetupOptions" CarOptions (":-D" MaxSteeringLockRange 0.5 2.0 0.05)))"#,
        )
        .unwrap();
        let ranges_no_drv =
            rbr_formats::setup::CarSetupRanges::from_lsp(&no_drv_opts, "gravel").unwrap();
        assert_eq!(ranges_no_drv.bumpstop_stiffness_front.max, 0.0);
        assert_eq!(ranges_no_drv.bumpstop_damping_bump_front.max, 0.0);
        menu.setup_doc.bumpstop_stiffness_front_ngp = None;
        menu.setup_bumpstop_supported = false;
        menu.selected_setup_row = 13;
        for key in [
            winit::keyboard::KeyCode::ArrowLeft,
            winit::keyboard::KeyCode::ArrowRight,
            winit::keyboard::KeyCode::PageUp,
            winit::keyboard::KeyCode::PageDown,
        ] {
            let cmd = menu.handle_key(key, false);
            assert!(
                matches!(cmd, super::MenuCommand::None),
                "disabled FIXED row nudge ({key:?}) must emit MenuCommand::None so live --setup is untouched"
            );
        }
        assert_eq!(
            menu.setup_doc.bumpstop_stiffness_front_ngp, None,
            "Garage must refuse to edit/save bumpstop override when physics does not support it"
        );
        menu.setup_car_key.clear();
        menu.reload_setup_for_selected_car();

        // Round 7/8/9 Finding #2: same-named `--physics` directory, symlink retargeting (both
        // standalone `Directory` AND loose stock `Vfs` overlay), and failed Garage reset must
        // never relabel or cross-apply setups across distinct backing packs!
        let alt_pack_dir = saves_dir.join("alt_override").join("Abarth Grande Punto S2000");
        let _ = std::fs::create_dir_all(&alt_pack_dir);
        let (_, installed_id, _) = menu.selected_setup_identity().expect("installed id");
        let fresh_id = src
            .resolve_pack_identity(&vfs, &surf_stem)
            .expect("fresh pack identity");
        assert_eq!(installed_id, fresh_id);
        assert!(
            rbr_formats::vfs::CarPhysicsSource::Directory(alt_pack_dir.clone())
                .resolve_pack_identity(&vfs, &surf_stem)
                .is_none(),
            "empty alt directory has no valid physics identity"
        );
        #[cfg(unix)]
        {
            use std::os::unix::fs::symlink;
            let installed_dir = match &src {
                rbr_formats::vfs::CarPhysicsSource::Directory(d) => d.clone(),
                _ => panic!("expected Directory source for Abarth"),
            };
            // Build a real modified Pack B (410,000 N/m front bumpstop) from the installed Abarth pack.
            let copy_pack = |dst: &std::path::Path, bump_k: u32| {
                let _ = std::fs::create_dir_all(dst.join("setups"));
                for f in ["common.lsp", "gravel.lsp", "r_gravel.lsp", "setups/d_gravel.lsp"] {
                    let mut txt = std::fs::read_to_string(installed_dir.join(f)).unwrap();
                    if f == "setups/d_gravel.lsp" {
                        txt = txt.replace("270000", &bump_k.to_string());
                    }
                    std::fs::write(dst.join(f), txt).unwrap();
                }
            };
            let pack_a = saves_dir.join("pack_a_270k");
            let pack_b = saves_dir.join("pack_b_410k");
            copy_pack(&pack_a, 270_000);
            copy_pack(&pack_b, 410_000);

            // 1. Directory `--physics` symlink retarget after rig load: rig keeps captured Pack B
            //    identity (410k) and rejects Garage A (270k) even after alias points to Pack A!
            let dir_link = saves_dir.join("dir_alias");
            let _ = std::fs::remove_file(&dir_link);
            symlink(&pack_b, &dir_link).unwrap();
            let rig_b = rbr_physics::CarPhysicsConfig::load(
                &vfs,
                "Abarth Grande Punto S2000",
                &rbr_formats::vfs::CarPhysicsSource::Directory(dir_link.clone()),
                rbr_physics::StageSurface::Gravel,
            )
            .unwrap();
            assert!((rig_b.wheels[0].bumpstop_stiffness - 410_000.0).abs() < 1.0);
            let _ = std::fs::remove_file(&dir_link);
            symlink(&pack_a, &dir_link).unwrap();
            let cfg_a = rbr_physics::CarPhysicsConfig::load(
                &vfs,
                "Abarth Grande Punto S2000",
                &rbr_formats::vfs::CarPhysicsSource::Directory(dir_link.clone()),
                rbr_physics::StageSurface::Gravel,
            )
            .unwrap();
            assert_ne!(
                rig_b.identity, cfg_a.identity,
                "retargeting Directory symlink after rig load must keep distinct backing identities"
            );

            // 2. Stock `Vfs` loose overlay (`Physics/c_xsara`) symlink retargeting:
            //    loading `c_xsara` through a symlink to Pack A vs Pack B captures distinct per-file
            //    `CarPhysicsIdentity` origins so neither queued LaunchDrive nor live KeyL cross-applies!
            let fake_root = saves_dir.join("fake_vfs_root");
            let _ = std::fs::create_dir_all(fake_root.join("Physics"));
            let xsara_link = fake_root.join("Physics").join("c_xsara");
            let _ = std::fs::remove_file(&xsara_link);
            symlink(&pack_a, &xsara_link).unwrap();
            let vfs_a = rbr_formats::vfs::RbrVfs::open_game_root(&fake_root).unwrap();
            let xsara_src = rbr_formats::vfs::CarPhysicsSource::Vfs {
                folder: "c_xsara".to_string(),
            };
            let vfs_cfg_a = rbr_physics::CarPhysicsConfig::load(
                &vfs_a,
                "Citroen Xsara WRC (stock)",
                &xsara_src,
                rbr_physics::StageSurface::Gravel,
            )
            .unwrap();
            let _ = std::fs::remove_file(&xsara_link);
            symlink(&pack_b, &xsara_link).unwrap();
            let vfs_b = rbr_formats::vfs::RbrVfs::open_game_root(&fake_root).unwrap();
            let vfs_cfg_b = rbr_physics::CarPhysicsConfig::load(
                &vfs_b,
                "Citroen Xsara WRC (stock)",
                &xsara_src,
                rbr_physics::StageSurface::Gravel,
            )
            .unwrap();
            assert_ne!(
                vfs_cfg_a.identity, vfs_cfg_b.identity,
                "retargeting loose stock VFS symlink must produce distinct CarPhysicsIdentity"
            );
            assert_eq!(
                xsara_src.resolve_pack_identity(&vfs_b, "gravel"),
                vfs_cfg_b.identity
            );
            assert_ne!(
                xsara_src.resolve_pack_identity(&vfs_b, "gravel"),
                vfs_cfg_a.identity
            );

            // 3. Failed Garage reset (`KeyR`) on a broken pack (common.lsp only, missing gravel.lsp
            //    & setups/d_gravel.lsp) must emit MenuCommand::None, clear setup_identity, refuse
            //    `KeyF` save so an existing save for that car is NOT overwritten, and after repair
            //    `KeyL` must commit `setup_car_key` so Single Stage Enter preserves the imported doc!
            let broken_root = saves_dir.join("broken_reset_root");
            let broken_pack = broken_root.join("Physics").join("BrokenPack");
            let _ = std::fs::create_dir_all(&broken_pack);
            std::fs::copy(pack_a.join("common.lsp"), broken_pack.join("common.lsp")).unwrap();
            let _ = std::fs::create_dir_all(broken_root.join("Cars").join("BrokenPack"));
            std::fs::write(
                broken_root.join("Cars").join("BrokenPack").join("BrokenPack.sgc"),
                b"",
            )
            .unwrap();
            let broken_saves = saves_dir.join("broken_saves");
            let mut broken_menu = super::LauncherMenu::new(
                &broken_root,
                broken_saves.clone(),
                None,
                None,
                "gravel",
                false,
                true,
            );
            // Pre-populate an existing 410k save slot for BrokenPack, seed stale 270k doc from A,
            // then press [R] and [F] while BrokenPack is broken: [F] must NOT clobber the 410k file!
            let broken_slot = broken_menu.saved_setup_path();
            let _ = std::fs::create_dir_all(broken_slot.parent().unwrap());
            std::fs::copy(pack_b.join("setups/d_gravel.lsp"), &broken_slot).unwrap();
            broken_menu.setup_doc = cfg_a.extract_setup();
            broken_menu.active_tab = super::MenuTab::Garage;
            let r_cmd = broken_menu.handle_key(winit::keyboard::KeyCode::KeyR, false);
            assert!(
                matches!(r_cmd, super::MenuCommand::None),
                "failed Garage KeyR reset must emit MenuCommand::None"
            );
            assert!(
                broken_menu.selected_setup_identity().is_none(),
                "failed Garage reload must clear identity and never synthesize from current_car()"
            );
            let _ = broken_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
            let slot_after_f =
                rbr_formats::setup::CarSetupDoc::load_from_file(&broken_slot).unwrap();
            assert_eq!(
                slot_after_f.bumpstop_stiffness_front_ngp,
                Some(410_000.0),
                "failed Garage reload must refuse [F] save and leave existing 410k slot untouched"
            );

            // Repair BrokenPack -> [L] imports 410k AND commits `setup_car_key` -> Single Stage
            // `reload_setup_for_selected_car()` keeps the imported 410k setup instead of reverting!
            copy_pack(&broken_pack, 270_000);
            let l_cmd = broken_menu.handle_key(winit::keyboard::KeyCode::KeyL, false);
            assert!(
                matches!(l_cmd, super::MenuCommand::ApplyLiveSetup { .. }),
                "repaired pack [L] must emit ApplyLiveSetup"
            );
            assert_eq!(
                broken_menu.setup_doc.bumpstop_stiffness_front_ngp,
                Some(410_000.0)
            );
            assert!(!broken_menu.setup_car_key.is_empty());
            assert!(broken_menu.reload_setup_for_selected_car());
            assert_eq!(
                broken_menu.setup_doc.bumpstop_stiffness_front_ngp,
                Some(410_000.0),
                "Single Stage start after [L] repair import must retain imported 410k setup"
            );

            // 4. Atomic same-path replacement of `setups/d_gravel.lsp` (270k -> 410k) must change
            //    `CarPhysicsIdentity` via content fingerprint!
            let id_before_replace = rbr_formats::vfs::CarPhysicsSource::Directory(broken_pack.clone())
                .resolve_pack_identity(&vfs, "gravel")
                .unwrap();
            std::fs::copy(
                pack_b.join("setups/d_gravel.lsp"),
                broken_pack.join("setups/d_gravel.lsp"),
            )
            .unwrap();
            let id_after_replace = rbr_formats::vfs::CarPhysicsSource::Directory(broken_pack.clone())
                .resolve_pack_identity(&vfs, "gravel")
                .unwrap();
            assert_ne!(
                id_before_replace, id_after_replace,
                "same-path replacement of d_gravel.lsp must produce a distinct CarPhysicsIdentity"
            );

            // 5. Malformed `snow.lsp` with valid `gravel.lsp`: reloading/importing for Snow must
            //    NOT fall back to `StageSurface::Gravel` or publish a Gravel identity!
            std::fs::write(broken_pack.join("snow.lsp"), b"((broken_unbalanced_lsp").unwrap();
            let physics_lsp_bytes = vfs
                .read("physics/physics.lsp")
                .expect("physics/physics.lsp in shipped vfs");
            std::fs::write(broken_root.join("Physics/physics.lsp"), &physics_lsp_bytes).unwrap();
            let snow_root_stage = broken_root.join("Maps");
            let _ = std::fs::create_dir_all(&snow_root_stage);
            // Copy real Snow stage track-13_O .col/.mat to verify Snow selection resolves authoritatively.
            for ext in ["col", "mat"] {
                let src_f = game_root.join(format!("Maps/track-13_O.{ext}"));
                assert!(src_f.is_file(), "expected shipped {}", src_f.display());
                std::fs::copy(&src_f, snow_root_stage.join(format!("track-13_O.{ext}"))).unwrap();
            }
            let snow_cfg_res = rbr_physics::CarPhysicsConfig::load(
                &vfs,
                "BrokenPack",
                &rbr_formats::vfs::CarPhysicsSource::Directory(broken_pack.clone()),
                rbr_physics::StageSurface::Snow,
            );
            assert!(
                snow_cfg_res.is_err(),
                "malformed snow.lsp must fail Snow load cleanly"
            );
            // Set a synthetic Snow stage in `broken_menu` (with conflicting GRAVEL hint to prove
            // authoritative `.mat` resolution) so resolved surface is Snow, then press [R] & [L]:
            broken_menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                spec: "Maps/track-13_O".to_string(),
                display_name: "Snow Test".to_string(),
                surface_hint: "GRAVEL".to_string(),
                length_km: 1.0,
                kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
            });
            broken_menu.selected_stage = broken_menu.catalog.stages.len() - 1;
            let snow_r_cmd = broken_menu.handle_key(winit::keyboard::KeyCode::KeyR, false);
            assert!(
                matches!(snow_r_cmd, super::MenuCommand::None),
                "malformed snow.lsp [R] must NOT fall back to Gravel or emit ApplyLiveSetup"
            );
            assert!(broken_menu.selected_setup_identity().is_none());
            let snow_slot = broken_menu.saved_setup_path();
            assert!(
                snow_slot
                    .file_name()
                    .unwrap()
                    .to_string_lossy()
                    .ends_with("_snow.lsp"),
                "authoritative track-13_O slot must target _snow.lsp, got {}",
                snow_slot.display()
            );
            std::fs::copy(pack_b.join("setups/d_gravel.lsp"), &snow_slot).unwrap();
            let snow_l_cmd = broken_menu.handle_key(winit::keyboard::KeyCode::KeyL, false);
            assert!(
                matches!(snow_l_cmd, super::MenuCommand::None),
                "malformed snow.lsp [L] must NOT fall back to Gravel or emit ApplyLiveSetup"
            );
            assert!(broken_menu.selected_setup_identity().is_none());

            // 6. Round 11 Finding #2: two valid cars with lossy-colliding punctuation
            //    (`audit-punto` vs `audit.punto`) must get distinct persistent save slots so
            //    saving one never overwrites or cross-loads into the other, and ambiguous legacy
            //    `audit_punto_gravel.lsp` is never silently adopted.
            let col_root = saves_dir.join("slug_collision_root");
            let col_saves = saves_dir.join("slug_collision_saves");
            for (folder, bump_k) in [("audit-punto", 270_000u32), ("audit.punto", 410_000u32)] {
                let pdir = col_root.join("Physics").join(folder);
                copy_pack(&pdir, bump_k);
                let cdir = col_root.join("Cars").join(folder);
                let _ = std::fs::create_dir_all(&cdir);
                std::fs::write(cdir.join(format!("{folder}.sgc")), b"").unwrap();
            }
            // Drop an ambiguous legacy filename that must NOT be silently read by either car.
            let _ = std::fs::create_dir_all(col_saves.join("setups"));
            std::fs::copy(
                pack_b.join("setups/d_gravel.lsp"),
                col_saves.join("setups").join("audit_punto_gravel.lsp"),
            )
            .unwrap();
            let mut col_menu = super::LauncherMenu::new(
                &col_root,
                col_saves.clone(),
                None,
                None,
                "gravel",
                false,
                true,
            );
            let idx_dash = col_menu
                .catalog
                .cars
                .iter()
                .position(|c| c.folder_name == "audit-punto")
                .expect("audit-punto car");
            let idx_dot = col_menu
                .catalog
                .cars
                .iter()
                .position(|c| c.folder_name == "audit.punto")
                .expect("audit.punto car");
            col_menu.selected_car = idx_dash;
            assert!(col_menu.reload_setup_for_selected_car());
            let slot_dash = col_menu.saved_setup_path();
            col_menu.active_tab = super::MenuTab::Garage;
            // Loading before saving must NOT adopt legacy `audit_punto_gravel.lsp`!
            assert!(matches!(
                col_menu.handle_key(winit::keyboard::KeyCode::KeyL, false),
                super::MenuCommand::None
            ));
            // Nudge row 13 on `audit-punto` (270k -> 272.5k) and save [F].
            col_menu.selected_setup_row = 13;
            let _ = col_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
            assert_eq!(col_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(272_500.0));
            let _ = col_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);

            // Switch to `audit.punto` (410k) and save [F]: must use a distinct path!
            col_menu.selected_car = idx_dot;
            assert!(col_menu.reload_setup_for_selected_car());
            let slot_dot = col_menu.saved_setup_path();
            assert_ne!(
                slot_dash, slot_dot,
                "audit-punto and audit.punto must have distinct persistent save slot paths"
            );
            assert_eq!(col_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(410_000.0));
            let _ = col_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);

            // Switch back to `audit-punto`, press [L]: must restore 272,500 (NOT 410,000)!
            col_menu.selected_car = idx_dash;
            assert!(col_menu.reload_setup_for_selected_car());
            let _ = col_menu.handle_key(winit::keyboard::KeyCode::KeyL, false);
            assert_eq!(
                col_menu.setup_doc.bumpstop_stiffness_front_ngp,
                Some(272_500.0),
                "saving audit.punto must not overwrite audit-punto's saved setup"
            );

            // 7. Round 12/13 forward AND reverse `physics.lsp` outage behavior on real shipped
            //    `Maps/track-13_O` (Snow `.mat` with conflicting GRAVEL catalog hint) and
            //    `Maps/track-4_O` (Gravel `.mat` with conflicting TARMAC hint):
            //    - Forward outage: starting without `physics.lsp` fails closed (never falls back
            //      to Gravel hint), and restoring `physics.lsp` recovers Snow on Garage reload.
            //    - Reverse outage: an existing Snow draft (275k) is preserved across Garage tab
            //      re-entry during a transient `physics.lsp` outage, `[F]`/`[L]` are refused so
            //      an existing Gravel save (272.5k) is NEVER overwritten, and restoring
            //      `physics.lsp` preserves the 275k Snow draft for Garage, `[F]`, and launch.
            {
                let rec_root = saves_dir.join("surface_recovery_root");
                let rec_saves = saves_dir.join("surface_recovery_saves");
                let _ = std::fs::create_dir_all(rec_root.join("Maps"));
                for stem in ["track-13_O", "track-4_O"] {
                    for ext in ["col", "mat"] {
                        let src_f = game_root.join(format!("Maps/{stem}.{ext}"));
                        assert!(src_f.is_file(), "expected shipped {}", src_f.display());
                        std::fs::copy(&src_f, rec_root.join(format!("Maps/{stem}.{ext}")))
                            .unwrap();
                    }
                }
                let rec_pack = rec_root.join("Physics").join("RecPunto");
                let _ = std::fs::create_dir_all(rec_pack.join("setups"));
                for f in [
                    "common.lsp",
                    "gravel.lsp",
                    "snow.lsp",
                    "r_gravel.lsp",
                    "r_snow.lsp",
                    "setups/d_gravel.lsp",
                    "setups/d_snow.lsp",
                ] {
                    std::fs::copy(installed_dir.join(f), rec_pack.join(f)).unwrap();
                }
                let rec_car_dir = rec_root.join("Cars").join("RecPunto");
                let _ = std::fs::create_dir_all(&rec_car_dir);
                std::fs::write(rec_car_dir.join("RecPunto.sgc"), b"").unwrap();

                let mut rec_menu = super::LauncherMenu::new(
                    &rec_root,
                    rec_saves,
                    None,
                    None,
                    "dry",
                    false,
                    true,
                );
                rec_menu.catalog.stages = vec![
                    rbr_formats::catalog::CatalogStage {
                        spec: "Maps/track-13_O".to_string(),
                        display_name: "Track 13".to_string(),
                        surface_hint: "GRAVEL".to_string(),
                        length_km: 1.0,
                        kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
                    },
                    rbr_formats::catalog::CatalogStage {
                        spec: "Maps/track-4_O".to_string(),
                        display_name: "Track 4".to_string(),
                        surface_hint: "TARMAC".to_string(),
                        length_km: 1.0,
                        kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
                    },
                ];
                rec_menu.selected_stage = 0; // Snow `track-13_O`

                // (a) Forward outage: `Physics/physics.lsp` is absent -> must fail closed (never
                //     substitute GRAVEL catalog hint as an authoritative setup or allow [F]/[L]).
                assert!(
                    !rec_menu.reload_setup_for_selected_car(),
                    "missing physics.lsp on a selected stage must fail closed instead of adopting catalog hint"
                );
                assert!(rec_menu.selected_setup_identity().is_none());
                rec_menu.active_tab = super::MenuTab::Garage;
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                assert!(
                    rec_menu
                        .status_message
                        .as_deref()
                        .unwrap_or("")
                        .contains("UNAVAILABLE"),
                    "[F] during surface outage must refuse save: {:?}",
                    rec_menu.status_message
                );
                assert!(matches!(
                    rec_menu.handle_key(winit::keyboard::KeyCode::KeyL, false),
                    super::MenuCommand::None
                ));

                // Restore `Physics/physics.lsp` -> explicit Garage reload MUST recover Snow!
                let rec_phys_lsp = rec_root.join("Physics/physics.lsp");
                std::fs::write(&rec_phys_lsp, &physics_lsp_bytes).unwrap();
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                assert_eq!(
                    rec_menu.setup_surface, "snow",
                    "restoring physics.lsp must recover Snow on Garage entry"
                );
                assert!(matches!(
                    rec_menu.selected_setup_identity(),
                    Some((_, _, rbr_physics::StageSurface::Snow))
                ));
                rec_menu.selected_setup_row = 13;
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(272_500.0));
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                let snow_save_path = rec_menu.saved_setup_path();
                assert!(
                    snow_save_path.is_file()
                        && snow_save_path
                            .file_name()
                            .unwrap()
                            .to_string_lossy()
                            .ends_with("_snow.lsp"),
                    "[F] save must target Snow slot after recovery: {}",
                    snow_save_path.display()
                );
                let car_sgc = rec_menu.current_car().unwrap().sgc_rel_path.clone();
                assert!(matches!(
                    rec_menu.garage_setup_override_for(&car_sgc, "Maps/track-13_O", "dry"),
                    Some(super::LaunchSetupOverride::Garage {
                        surface: rbr_physics::StageSurface::Snow,
                        ref setup,
                        ..
                    }) if setup.bumpstop_stiffness_front_ngp == Some(272_500.0)
                ));

                // (b) Reverse outage: save Gravel setup at 272,500 N/m on `track-4_O`, switch to
                //     Snow `track-13_O` and edit draft to 275,000 N/m, then remove `physics.lsp`.
                rec_menu.selected_stage = 1; // Gravel `track-4_O`
                assert!(rec_menu.reload_setup_for_selected_car());
                assert_eq!(rec_menu.setup_surface, "gravel");
                rec_menu.selected_setup_row = 13;
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(272_500.0));
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                let gravel_save_path = rec_menu.saved_setup_path();
                assert!(
                    gravel_save_path.is_file()
                        && gravel_save_path
                            .file_name()
                            .unwrap()
                            .to_string_lossy()
                            .ends_with("_gravel.lsp")
                );

                // Switch back to Snow `track-13_O` and edit draft to 275,000 N/m (unsaved).
                rec_menu.selected_stage = 0;
                assert!(rec_menu.reload_setup_for_selected_car());
                assert_eq!(rec_menu.setup_surface, "snow");
                rec_menu.selected_setup_row = 13;
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(275_000.0));

                // Remove `physics.lsp` and re-enter Garage with selection unchanged!
                std::fs::remove_file(&rec_phys_lsp).unwrap();
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                assert_eq!(
                    rec_menu.setup_surface, "snow",
                    "reverse outage on unchanged selection must keep Snow surface"
                );
                assert_eq!(
                    rec_menu.setup_doc.bumpstop_stiffness_front_ngp,
                    Some(275_000.0),
                    "reverse outage on unchanged selection must preserve edited 275k Snow draft"
                );
                assert!(matches!(
                    rec_menu.selected_setup_identity(),
                    Some((_, _, rbr_physics::StageSurface::Snow))
                ));

                // Pressing [F] or [L] during the outage must refuse and leave Gravel save untouched!
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                let gravel_saved_doc =
                    rbr_formats::setup::CarSetupDoc::load_from_file(&gravel_save_path).unwrap();
                assert_eq!(
                    gravel_saved_doc.bumpstop_stiffness_front_ngp,
                    Some(272_500.0),
                    "[F] during reverse outage must NOT overwrite existing Gravel save"
                );
                assert!(matches!(
                    rec_menu.handle_key(winit::keyboard::KeyCode::KeyL, false),
                    super::MenuCommand::None
                ));
                assert_eq!(
                    rec_menu.setup_doc.bumpstop_stiffness_front_ngp,
                    Some(275_000.0),
                    "[L] during reverse outage must keep in-memory 275k Snow draft"
                );

                // Restore `physics.lsp` and re-enter Garage: Snow draft 275k MUST still be live
                // and emitted in the launch override!
                std::fs::write(&rec_phys_lsp, &physics_lsp_bytes).unwrap();
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                assert_eq!(rec_menu.setup_surface, "snow");
                assert_eq!(
                    rec_menu.setup_doc.bumpstop_stiffness_front_ngp,
                    Some(275_000.0),
                    "restoring physics.lsp must preserve edited 275k Snow draft"
                );
                assert!(matches!(
                    rec_menu.garage_setup_override_for(&car_sgc, "Maps/track-13_O", "dry"),
                    Some(super::LaunchSetupOverride::Garage {
                        surface: rbr_physics::StageSurface::Snow,
                        ref setup,
                        ..
                    }) if setup.bumpstop_stiffness_front_ngp == Some(275_000.0)
                ));
                // Saving now writes 275k to Snow without touching Gravel (still 272.5k).
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                assert_eq!(
                    rbr_formats::setup::CarSetupDoc::load_from_file(&snow_save_path)
                        .unwrap()
                        .bumpstop_stiffness_front_ngp,
                    Some(275_000.0)
                );
                assert_eq!(
                    rbr_formats::setup::CarSetupDoc::load_from_file(&gravel_save_path)
                        .unwrap()
                        .bumpstop_stiffness_front_ngp,
                    Some(272_500.0)
                );

                // Changing weather condition during an outage must NOT keep stale Snow identity.
                std::fs::remove_file(&rec_phys_lsp).unwrap();
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyV, false);
                assert!(
                    rec_menu.selected_setup_identity().is_none(),
                    "changing weather during surface outage must fail closed"
                );
                // Display check (Round 13 Low finding): when identity is cleared during an outage,
                // Garage panel must show UNAVAILABLE across parameter rows, bounds header, and
                // saved slot badge — never stale setup values, R_SNOW.LSP, or NONE YET!
                rec_menu.active_tab = super::MenuTab::Garage;
                let unavail_panel = rec_menu
                    .to_overlay_state()
                    .panel
                    .expect("garage panel during outage");
                assert_eq!(unavail_panel.header_right, "GARAGE // SETUP UNAVAILABLE");
                assert_eq!(unavail_panel.left_rows[0].value_text, "UNAVAILABLE");
                assert_eq!(unavail_panel.left_rows[13].value_text, "UNAVAILABLE");
                let slot_line = unavail_panel
                    .right_lines
                    .iter()
                    .find(|l| l.left == "SAVED .LSP SLOT")
                    .expect("SAVED .LSP SLOT line");
                assert_eq!(
                    slot_line.right, "UNAVAILABLE",
                    "outage with unknown surface must display UNAVAILABLE slot badge, not NONE YET or PRESENT"
                );
                assert!(
                    unavail_panel
                        .right_lines
                        .iter()
                        .all(|l| !l.right.contains("R_SNOW")),
                    "invalidated Garage panel must not display stale R_SNOW.LSP"
                );

                // (c) Round 14: Stage metadata outages (classic `.mat` removed while `.col` stays,
                //     malformed 0-byte `.mat`, Hotseat captured on Snow then `.mat` removed, empty
                //     `physics.lsp`, BTB `track.ini` / `[INFO].physics` removed, plus `.col`-only
                //     and `.mat`-only positive baselines).
                std::fs::write(&rec_phys_lsp, &physics_lsp_bytes).unwrap();
                rec_menu.condition_idx = 0; // dry
                rec_menu.selected_stage = 0; // Snow `track-13_O`
                rec_menu.setup_car_key.clear();
                assert!(rec_menu.reload_setup_for_selected_car());
                assert_eq!(rec_menu.setup_surface, "snow");
                // Edit Snow draft to 275,000 N/m (unsaved vs Gravel's 272,500 N/m).
                rec_menu.active_tab = super::MenuTab::Garage;
                rec_menu.selected_setup_row = 13;
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(275_000.0));

                // Remove ONLY `track-13_O.mat` while `track-13_O.col` stays in place!
                let track13_mat = rec_root.join("Maps/track-13_O.mat");
                let track13_mat_bytes = std::fs::read(&track13_mat).unwrap();
                std::fs::remove_file(&track13_mat).unwrap();

                // Re-enter Garage: must preserve 275k Snow draft (NOT fall back to Gravel 270k!).
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                assert_eq!(rec_menu.setup_surface, "snow");
                assert_eq!(
                    rec_menu.setup_doc.bumpstop_stiffness_front_ngp,
                    Some(275_000.0),
                    "removing .mat with .col present must preserve Snow draft on unchanged selection"
                );
                // [F] and [L] must refuse and leave Gravel save at 272,500 N/m!
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                assert_eq!(
                    rbr_formats::setup::CarSetupDoc::load_from_file(&gravel_save_path)
                        .unwrap()
                        .bumpstop_stiffness_front_ngp,
                    Some(272_500.0),
                    "[F] after .mat vanishes must NOT overwrite Gravel save"
                );
                assert!(matches!(
                    rec_menu.handle_key(winit::keyboard::KeyCode::KeyL, false),
                    super::MenuCommand::None
                ));
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(275_000.0));

                // Malformed (0-byte) `.mat` present with `.col`: must also return Unavailable,
                // preserve draft on re-entry, and refuse [F]/[L]/[R]!
                std::fs::write(&track13_mat, b"").unwrap();
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                assert_eq!(rec_menu.setup_surface, "snow");
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(275_000.0));
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                assert_eq!(
                    rbr_formats::setup::CarSetupDoc::load_from_file(&gravel_save_path)
                        .unwrap()
                        .bumpstop_stiffness_front_ngp,
                    Some(272_500.0)
                );
                // [R] with malformed `.mat` must fail closed (MenuCommand::None, identity=None),
                // never emitting ApplyLiveSetup for Gravel!
                assert!(matches!(
                    rec_menu.handle_key(winit::keyboard::KeyCode::KeyR, false),
                    super::MenuCommand::None
                ));
                assert!(rec_menu.selected_setup_identity().is_none());

                // Restore `.mat`: reload recovers Snow!
                std::fs::write(&track13_mat, &track13_mat_bytes).unwrap();
                assert!(rec_menu.reload_setup_for_selected_car());
                assert_eq!(rec_menu.setup_surface, "snow");

                // Hotseat captured on Snow `track-13_O`, then Garage switched to Gravel `track-4_O`
                // while healthy, then Snow `.mat` removed -> Hotseat launch MUST NOT queue a Gravel
                // override for the Snow destination!
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit2, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyH, false);
                rec_menu.selected_stage = 1; // Gravel `track-4_O`
                assert!(rec_menu.reload_setup_for_selected_car());
                assert_eq!(rec_menu.setup_surface, "gravel");
                std::fs::remove_file(&track13_mat).unwrap();
                let hs_cmd = rec_menu.handle_key(winit::keyboard::KeyCode::Enter, false);
                match hs_cmd {
                    super::MenuCommand::LaunchDrive {
                        stage_spec,
                        setup_override,
                        ..
                    } => {
                        assert_eq!(stage_spec, "Maps/track-13_O");
                        assert!(
                            setup_override.is_none(),
                            "Hotseat captured on Snow must NOT receive a Gravel override after .mat disappears"
                        );
                    }
                    other => panic!("expected Hotseat LaunchDrive, got {other:?}"),
                }
                rec_menu.open = true;
                rec_menu.active_hotseat = None;
                std::fs::write(&track13_mat, &track13_mat_bytes).unwrap();

                // Empty (0-byte) `physics.lsp` with no NGP overlay must fail SurfaceDatabase load
                // rather than classifying Tarmac/Snow tiles as Gravel!
                std::fs::write(&rec_phys_lsp, b"").unwrap();
                let empty_vfs = rbr_formats::vfs::RbrVfs::open_game_root(&rec_root).unwrap();
                assert!(
                    rbr_physics::SurfaceDatabase::load_from_vfs(&empty_vfs).is_err(),
                    "0-byte physics.lsp without NGP overlay must fail SurfaceDatabase::load_from_vfs"
                );
                std::fs::write(&rec_phys_lsp, &physics_lsp_bytes).unwrap();

                // Genuine `.col`-only classic stage (never had `.mat`) keeps Gravel default, and
                // `.mat`-only stage path resolves Snow without double-prefixing `Maps/Maps/...`.
                std::fs::copy(
                    game_root.join("Maps/track-13_O.col"),
                    rec_root.join("Maps/genuine_col_only.col"),
                )
                .unwrap();
                std::fs::copy(
                    game_root.join("Maps/track-13_O.mat"),
                    rec_root.join("Maps/genuine_mat_only.mat"),
                )
                .unwrap();
                rec_menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                    spec: "Maps/genuine_col_only".to_string(),
                    display_name: "Col Only".to_string(),
                    surface_hint: "GRAVEL".to_string(),
                    length_km: 1.0,
                    kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
                });
                rec_menu.selected_stage = rec_menu.catalog.stages.len() - 1;
                assert!(rec_menu.reload_setup_for_selected_car());
                assert_eq!(rec_menu.setup_surface, "gravel");
                rec_menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                    spec: "Maps/genuine_mat_only".to_string(),
                    display_name: "Mat Only".to_string(),
                    surface_hint: "GRAVEL".to_string(),
                    length_km: 1.0,
                    kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
                });
                rec_menu.selected_stage = rec_menu.catalog.stages.len() - 1;
                assert!(rec_menu.reload_setup_for_selected_car());
                assert_eq!(
                    rec_menu.setup_surface, "snow",
                    ".mat-only classic stage path must resolve authoritatively without double Maps/ prefix"
                );

                // Shipped BTB `Bareyo` (`physics = tarmac`): removing `track.ini` OR stripping
                // `[INFO].physics` must preserve the Tarmac draft on unchanged selection and refuse
                // [F] so the Gravel save stays 272,500 N/m!
                let shipped_bareyo = game_root.join("RX_CONTENT/Tracks/Bareyo");
                if shipped_bareyo.join("track.ini").is_file()
                    && shipped_bareyo.join("objectlist.ini").is_file()
                {
                    let btb_dir = rec_root.join("RX_CONTENT/Tracks/Bareyo");
                    let _ = std::fs::create_dir_all(&btb_dir);
                    for f in ["track.ini", "objectlist.ini", "materials.ini"] {
                        if shipped_bareyo.join(f).is_file() {
                            std::fs::copy(shipped_bareyo.join(f), btb_dir.join(f)).unwrap();
                        }
                    }
                    for f in ["tarmac.lsp", "r_tarmac.lsp", "setups/d_tarmac.lsp"] {
                        std::fs::copy(installed_dir.join(f), rec_pack.join(f)).unwrap();
                    }
                    rec_menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                        spec: "Bareyo".to_string(),
                        display_name: "Bareyo".to_string(),
                        surface_hint: "TARMAC".to_string(),
                        length_km: 7.5,
                        kind: rbr_formats::catalog::StageFormatKind::BtbRx,
                    });
                    rec_menu.selected_stage = rec_menu.catalog.stages.len() - 1;
                    assert!(rec_menu.reload_setup_for_selected_car());
                    assert_eq!(rec_menu.setup_surface, "tarmac");
                    rec_menu.active_tab = super::MenuTab::Garage;
                    rec_menu.selected_setup_row = 13;
                    let orig_tarmac_bump = rec_menu.setup_doc.bumpstop_stiffness_front_ngp;
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
                    let edited_tarmac_bump = rec_menu.setup_doc.bumpstop_stiffness_front_ngp;
                    assert_ne!(edited_tarmac_bump, orig_tarmac_bump);

                    let btb_track_ini = btb_dir.join("track.ini");
                    let track_ini_bytes = std::fs::read(&btb_track_ini).unwrap();
                    // (1) Remove `track.ini` entirely:
                    std::fs::remove_file(&btb_track_ini).unwrap();
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                    assert_eq!(rec_menu.setup_surface, "tarmac");
                    assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, edited_tarmac_bump);
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                    assert_eq!(
                        rbr_formats::setup::CarSetupDoc::load_from_file(&gravel_save_path)
                            .unwrap()
                            .bumpstop_stiffness_front_ngp,
                        Some(272_500.0),
                        "removing Bareyo track.ini + [F] must NOT overwrite Gravel save"
                    );
                    // (2) Strip `[INFO].physics` only:
                    std::fs::write(&btb_track_ini, b"[INFO]\nname = Bareyo\n").unwrap();
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                    assert_eq!(rec_menu.setup_surface, "tarmac");
                    assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, edited_tarmac_bump);
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                    assert_eq!(
                        rbr_formats::setup::CarSetupDoc::load_from_file(&gravel_save_path)
                            .unwrap()
                            .bumpstop_stiffness_front_ngp,
                        Some(272_500.0),
                        "stripping Bareyo [INFO].physics + [F] must NOT overwrite Gravel save"
                    );
                    // Restore `track.ini`: Tarmac draft stays preserved!
                    std::fs::write(&btb_track_ini, &track_ini_bytes).unwrap();
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                    assert_eq!(rec_menu.setup_surface, "tarmac");
                    assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, edited_tarmac_bump);
                }

                // (d) Round 15 regressions:
                // 1. Partial `physics.lsp` missing one material ID (ID 37) must NOT flip a
                //    200x Tarmac + 56x Gravel tile to Gravel or overwrite the Gravel save;
                //    inverse mix (16x Tarmac + 240x unknown ID 254) must also fail closed rather
                //    than disagreeing with `StageCollision::load_stage`!
                let make_single_tile_mat = |cells: [u8; 256]| -> Vec<u8> {
                    let mut buf = Vec::new();
                    buf.extend_from_slice(&1u32.to_le_bytes());
                    buf.extend_from_slice(b"standard dry new\0");
                    buf.extend_from_slice(&1u32.to_le_bytes());
                    buf.extend_from_slice(&16u32.to_le_bytes());
                    buf.extend_from_slice(&16u32.to_le_bytes());
                    buf.extend_from_slice(&cells);
                    buf
                };
                let mut mix_tarmac = [1u8; 256];
                for c in mix_tarmac.iter_mut().take(200) {
                    *c = 37;
                }
                let partial_base = rec_root.join("Maps/partial_db_stage");
                std::fs::copy(
                    game_root.join("Maps/track-13_O.col"),
                    partial_base.with_extension("col"),
                )
                .unwrap();
                std::fs::write(
                    partial_base.with_extension("mat"),
                    make_single_tile_mat(mix_tarmac),
                )
                .unwrap();
                let full_vfs = rbr_formats::vfs::RbrVfs::open_game_root(&rec_root).unwrap();
                let full_db = rbr_physics::SurfaceDatabase::load_from_vfs(&full_vfs).unwrap();
                assert_eq!(
                    rbr_physics::StageCollision::resolve_stage_surface_detailed(
                        &partial_base,
                        "dry",
                        "new",
                        &full_db,
                    ),
                    Some(rbr_physics::StageSurfaceOutcome::Explicit(
                        rbr_physics::StageSurface::Tarmac
                    )),
                    "200x ID 37 + 56x ID 1 must resolve Explicit(Tarmac) with full physics.lsp"
                );
                // Strip only `; id 37` binding from `physics.lsp` copy:
                let phys_text = rbr_formats::reader::decode_latin1(&physics_lsp_bytes);
                let stripped_phys = phys_text.replace("; id 37", "; id_removed_37");
                assert_ne!(stripped_phys, phys_text, "expected `; id 37` in shipped physics.lsp");
                std::fs::write(&rec_phys_lsp, stripped_phys.as_bytes()).unwrap();
                let partial_vfs = rbr_formats::vfs::RbrVfs::open_game_root(&rec_root).unwrap();
                let partial_db = rbr_physics::SurfaceDatabase::load_from_vfs(&partial_vfs).unwrap();
                assert!(partial_db.material_count() > 100);
                assert_eq!(
                    rbr_physics::StageCollision::resolve_stage_surface_detailed(
                        &partial_base,
                        "dry",
                        "new",
                        &partial_db,
                    ),
                    None,
                    "losing material ID 37 must fail closed instead of authorizing Gravel"
                );
                // Inverse mix: 16x Tarmac ID 37 + 240x unknown ID 254 against full DB must also fail closed!
                std::fs::write(&rec_phys_lsp, &physics_lsp_bytes).unwrap();
                let mut mix_unknown = [254u8; 256];
                for c in mix_unknown.iter_mut().take(16) {
                    *c = 37;
                }
                std::fs::write(
                    partial_base.with_extension("mat"),
                    make_single_tile_mat(mix_unknown),
                )
                .unwrap();
                assert_eq!(
                    rbr_physics::StageCollision::resolve_stage_surface_detailed(
                        &partial_base,
                        "dry",
                        "new",
                        &full_db,
                    ),
                    None,
                    "16x Tarmac + 240x unknown ID 254 must fail closed instead of diverging from driving loader"
                );

                // 2. Preserved-draft outage slot badge: saved Snow + unsaved edit + remove `.mat`
                //    + `[F]` / Garage re-entry must show `SAVED .LSP SLOT == UNAVAILABLE` (not stale
                //    `PRESENT`) while keeping the edited Snow draft intact, and restore `PRESENT`
                //    once `.mat` returns!
                rec_menu.selected_stage = 0; // Snow `track-13_O` (already saved above!)
                rec_menu.setup_car_key.clear();
                assert!(rec_menu.reload_setup_for_selected_car());
                assert_eq!(rec_menu.setup_surface, "snow");
                rec_menu.active_tab = super::MenuTab::Garage;
                rec_menu.selected_setup_row = 13;
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(272_500.0));
                std::fs::remove_file(&track13_mat).unwrap();
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyF, false);
                let preserved_outage_panel = rec_menu
                    .to_overlay_state()
                    .panel
                    .expect("preserved draft outage panel");
                let preserved_slot = preserved_outage_panel
                    .right_lines
                    .iter()
                    .find(|l| l.left == "SAVED .LSP SLOT")
                    .expect("SAVED .LSP SLOT");
                assert_eq!(
                    preserved_slot.right, "UNAVAILABLE",
                    "preserved draft during outage after [F] must display UNAVAILABLE slot badge, not stale PRESENT"
                );
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(272_500.0));
                let reentered_panel = rec_menu
                    .to_overlay_state()
                    .panel
                    .expect("reentered outage panel");
                assert_eq!(
                    reentered_panel
                        .right_lines
                        .iter()
                        .find(|l| l.left == "SAVED .LSP SLOT")
                        .unwrap()
                        .right,
                    "UNAVAILABLE",
                    "re-entering Garage during outage must keep UNAVAILABLE slot badge"
                );
                std::fs::write(&track13_mat, &track13_mat_bytes).unwrap();
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit1, false);
                let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit4, false);
                assert_eq!(rec_menu.setup_doc.bumpstop_stiffness_front_ngp, Some(272_500.0));
                assert_eq!(
                    rec_menu
                        .to_overlay_state()
                        .panel
                        .unwrap()
                        .right_lines
                        .iter()
                        .find(|l| l.left == "SAVED .LSP SLOT")
                        .unwrap()
                        .right,
                    "PRESENT",
                    "restoring .mat must restore PRESENT slot badge while preserving Snow draft"
                );

                #[cfg(unix)]
                {
                    use std::os::unix::fs::symlink;

                    // 3. Hotseat captured through directory symlink: retargeting the symlink to a
                    //    directory without `.mat` must STILL honor the logical stage expectation
                    //    and refuse to queue a Gravel override onto the Snow Hotseat destination!
                    let dir_with_mat = rec_root.join("Maps/SnowRealWithMat");
                    let dir_without_mat = rec_root.join("Maps/SnowRealNoMat");
                    let _ = std::fs::create_dir_all(&dir_with_mat);
                    let _ = std::fs::create_dir_all(&dir_without_mat);
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        dir_with_mat.join("track-777_N.col"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.mat"),
                        dir_with_mat.join("track-777_N.mat"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        dir_without_mat.join("track-777_N.col"),
                    )
                    .unwrap();
                    let sym_dir = rec_root.join("Maps/SnowMounted");
                    let _ = std::fs::remove_file(&sym_dir);
                    symlink(&dir_with_mat, &sym_dir).unwrap();
                    rec_menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                        spec: "Maps/SnowMounted/track-777_N".to_string(),
                        display_name: "Snow Mounted".to_string(),
                        surface_hint: "GRAVEL".to_string(),
                        length_km: 1.0,
                        kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
                    });
                    rec_menu.selected_stage = rec_menu.catalog.stages.len() - 1;
                    assert!(rec_menu.reload_setup_for_selected_car());
                    assert_eq!(rec_menu.setup_surface, "snow");
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit2, false);
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyH, false);
                    // Switch Garage to Gravel `track-4_O`, then repoint symlink to dir without `.mat`:
                    rec_menu.selected_stage = 1;
                    assert!(rec_menu.reload_setup_for_selected_car());
                    assert_eq!(rec_menu.setup_surface, "gravel");
                    std::fs::remove_file(&sym_dir).unwrap();
                    symlink(&dir_without_mat, &sym_dir).unwrap();
                    let sym_hs_cmd = rec_menu.handle_key(winit::keyboard::KeyCode::Enter, false);
                    match sym_hs_cmd {
                        super::MenuCommand::LaunchDrive {
                            stage_spec,
                            setup_override,
                            ..
                        } => {
                            assert_eq!(stage_spec, "Maps/SnowMounted/track-777_N");
                            assert!(
                                setup_override.is_none(),
                                "retargeting Snow symlink to .mat-less dir must NOT apply Gravel override"
                            );
                        }
                        other => panic!("expected symlink Hotseat LaunchDrive, got {other:?}"),
                    }
                    rec_menu.open = true;
                    rec_menu.active_hotseat = None;
                    // Equivalent `..` spelling through a real non-symlink directory (`Maps/Plain/..`)
                    // must STILL match the recorded `Maps/SnowMounted/track-777_N` expectation after
                    // symlink retargeting!
                    let plain_dir = rec_root.join("Maps/Plain");
                    let _ = std::fs::create_dir_all(&plain_dir);
                    assert!(
                        rec_menu
                            .garage_setup_override_for(
                                &car_sgc,
                                "Maps/Plain/../SnowMounted/track-777_N",
                                "dry",
                            )
                            .is_none(),
                        "equivalent Maps/Plain/../SnowMounted/track-777_N must not bypass retargeted mount expectation"
                    );
                    // Replacing a real directory before `..` with a symlink to a `.col`-only target
                    // must STILL honor the recorded expectation for that exact spelling!
                    let swap_plain = rec_root.join("Maps/SwapPlain");
                    let swap_outdoor_branch = rec_root.join("OutdoorSwap/Branch");
                    let swap_outdoor_target = rec_root.join("OutdoorSwap/SwapStageDir");
                    let swap_real_stage = rec_root.join("Maps/SwapStageDir");
                    let _ = std::fs::create_dir_all(&swap_plain);
                    let _ = std::fs::create_dir_all(&swap_outdoor_branch);
                    let _ = std::fs::create_dir_all(&swap_outdoor_target);
                    let _ = std::fs::create_dir_all(&swap_real_stage);
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        swap_real_stage.join("track-888_N.col"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.mat"),
                        swap_real_stage.join("track-888_N.mat"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        swap_outdoor_target.join("track-888_N.col"),
                    )
                    .unwrap();
                    // Observe `Maps/SwapPlain/../SwapStageDir/track-888_N` while `SwapPlain` is a real dir with Snow `.mat`:
                    let _ = rec_menu.garage_setup_override_for(
                        &car_sgc,
                        "Maps/SwapPlain/../SwapStageDir/track-888_N",
                        "dry",
                    );
                    // Replace `SwapPlain` dir with symlink -> `OutdoorSwap/Branch` (where `../SwapStageDir` has `.col` only):
                    std::fs::remove_dir(&swap_plain).unwrap();
                    symlink(&swap_outdoor_branch, &swap_plain).unwrap();
                    assert!(
                        rec_menu
                            .garage_setup_override_for(
                                &car_sgc,
                                "Maps/SwapPlain/../SwapStageDir/track-888_N",
                                "dry",
                            )
                            .is_none(),
                        "replacing real dir before `..` with symlink to .col-only target must NOT authorize Gravel override"
                    );
                    // Composed real-dir `..` segments: observe `Maps/KeepDir/../CompPlain/../CompStage/track-889_N`,
                    // replace `CompPlain` with symlink to a `.col`-only target while `KeepDir` stays real,
                    // then query the shorter equivalent spelling `Maps/CompPlain/../CompStage/track-889_N`:
                    let keep_dir = rec_root.join("Maps/KeepDir");
                    let comp_plain = rec_root.join("Maps/CompPlain");
                    let comp_stage = rec_root.join("Maps/CompStage");
                    let comp_out_branch = rec_root.join("OutdoorComp/Branch");
                    let comp_out_stage = rec_root.join("OutdoorComp/CompStage");
                    for d in [&keep_dir, &comp_plain, &comp_stage, &comp_out_branch, &comp_out_stage] {
                        let _ = std::fs::create_dir_all(d);
                    }
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        comp_stage.join("track-889_N.col"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.mat"),
                        comp_stage.join("track-889_N.mat"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        comp_out_stage.join("track-889_N.col"),
                    )
                    .unwrap();
                    let _ = rec_menu.garage_setup_override_for(
                        &car_sgc,
                        "Maps/KeepDir/../CompPlain/../CompStage/track-889_N",
                        "dry",
                    );
                    std::fs::remove_dir(&comp_plain).unwrap();
                    symlink(&comp_out_branch, &comp_plain).unwrap();
                    assert!(
                        rec_menu
                            .garage_setup_override_for(
                                &car_sgc,
                                "Maps/CompPlain/../CompStage/track-889_N",
                                "dry",
                            )
                            .is_none(),
                        "omitting unchanged real KeepDir/.. after CompPlain swap must NOT authorize Gravel override"
                    );
                    // Mixed partial drop + symlink-to-real `Mount/..` (Round 19 repro):
                    // Observe `Maps/KeepA/../KeepB/../PlainM/../MountM/../track-890_N` where
                    // `Maps/MountM` is a symlink -> `OrigBranch` (`Orig/track-890_N` has Snow `.mat`).
                    // Replace ONLY `PlainM` with symlink -> `NowRoot/Branch` where `NowRoot/MountM`
                    // is a real dir and `NowRoot/track-890_N` has `.col` only. Dropping only `KeepA/..`
                    // (`Maps/KeepB/../PlainM/../MountM/../track-890_N`) must STILL match via live OS
                    // canonicalization and refuse Gravel override!
                    let keep_a = rec_root.join("Maps/KeepA");
                    let keep_b = rec_root.join("Maps/KeepB");
                    let plain_m = rec_root.join("Maps/PlainM");
                    let orig_root = rec_root.join("OrigMixed");
                    let orig_branch = orig_root.join("Branch");
                    let now_root = rec_root.join("NowMixed");
                    let now_branch = now_root.join("Branch");
                    let now_mount = now_root.join("MountM");
                    for d in [
                        &keep_a,
                        &keep_b,
                        &plain_m,
                        &orig_branch,
                        &now_branch,
                        &now_mount,
                    ] {
                        let _ = std::fs::create_dir_all(d);
                    }
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        orig_root.join("track-890_N.col"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.mat"),
                        orig_root.join("track-890_N.mat"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        now_root.join("track-890_N.col"),
                    )
                    .unwrap();
                    let mount_m = rec_root.join("Maps/MountM");
                    let _ = std::fs::remove_file(&mount_m);
                    symlink(&orig_branch, &mount_m).unwrap();
                    let _ = rec_menu.garage_setup_override_for(
                        &car_sgc,
                        "Maps/KeepA/../KeepB/../PlainM/../MountM/../track-890_N",
                        "dry",
                    );
                    std::fs::remove_dir(&plain_m).unwrap();
                    symlink(&now_branch, &plain_m).unwrap();
                    assert!(
                        rec_menu
                            .garage_setup_override_for(
                                &car_sgc,
                                "Maps/KeepB/../PlainM/../MountM/../track-890_N",
                                "dry",
                            )
                            .is_none(),
                        "dropping only KeepA/.. after PlainM swap with NowMixed/MountM real dir must NOT authorize Gravel override"
                    );
                    // Round 20 Finding #1: extensionless non-BTB directory symlink next to a
                    // classic `.col` stage (`Maps/RecordedDir/track-992_N` -> empty dir
                    // `Maps/OtherDir/track-992_N`) must NOT alias the unrelated classic stage
                    // `Maps/OtherDir/track-992_N.col`!
                    let rec_dir = rec_root.join("Maps/RecordedDir");
                    let other_dir = rec_root.join("Maps/OtherDir");
                    let other_empty_subdir = other_dir.join("track-992_N");
                    for d in [&rec_dir, &other_dir, &other_empty_subdir] {
                        let _ = std::fs::create_dir_all(d);
                    }
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        rec_dir.join("track-992_N.col"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.mat"),
                        rec_dir.join("track-992_N.mat"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        other_dir.join("track-992_N.col"),
                    )
                    .unwrap();
                    // Observe `Maps/RecordedDir/track-992_N` with Snow `.mat`, then place an
                    // extensionless symlink next to it pointing to `Maps/OtherDir/track-992_N`:
                    let _ = rec_menu.garage_setup_override_for(
                        &car_sgc,
                        "Maps/RecordedDir/track-992_N",
                        "dry",
                    );
                    let extless_link = rec_dir.join("track-992_N");
                    let _ = std::fs::remove_file(&extless_link);
                    symlink(&other_empty_subdir, &extless_link).unwrap();
                    assert!(
                        matches!(
                            rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/OtherDir/track-992_N",
                                "dry",
                            ),
                            Some(super::LaunchSetupOverride::Garage {
                                surface: rbr_physics::StageSurface::Gravel,
                                ..
                            })
                        ),
                        "extensionless non-BTB dir symlink next to RecordedDir/track-992_N.col must NOT block unrelated OtherDir/track-992_N Gravel override"
                    );

                    // Round 20 Finding #2: on case-insensitive volumes (e.g. macOS APFS), a
                    // case-variant stem (`Maps/CaseMount/TRACK-991_n`) resolving to the same
                    // `.col` inode after retargeting `CaseMount` must STILL match the recorded
                    // `Maps/CaseMount/track-991_N` Snow expectation!
                    let case_with_mat = rec_root.join("Maps/CaseWithMat");
                    let case_no_mat = rec_root.join("Maps/CaseNoMat");
                    for d in [&case_with_mat, &case_no_mat] {
                        let _ = std::fs::create_dir_all(d);
                    }
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        case_with_mat.join("track-991_N.col"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.mat"),
                        case_with_mat.join("track-991_N.mat"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        case_no_mat.join("track-991_N.col"),
                    )
                    .unwrap();
                    let case_mount = rec_root.join("Maps/CaseMount");
                    let _ = std::fs::remove_file(&case_mount);
                    symlink(&case_with_mat, &case_mount).unwrap();
                    let _ = rec_menu.garage_setup_override_for(
                        &car_sgc,
                        "Maps/CaseMount/track-991_N",
                        "dry",
                    );
                    std::fs::remove_file(&case_mount).unwrap();
                    symlink(&case_no_mat, &case_mount).unwrap();
                    // Only assert case-alias equivalence when the filesystem actually treats
                    // `TRACK-991_n.col` as the same existing file as `track-991_N.col`.
                    if case_mount.join("TRACK-991_n.col").is_file() {
                        assert!(
                            rec_menu
                                .garage_setup_override_for(
                                    &car_sgc,
                                    "Maps/CaseMount/TRACK-991_n",
                                    "dry",
                                )
                                .is_none(),
                            "case-alias stem on case-insensitive volume must NOT authorize Gravel override after mount retarget"
                        );
                    }

                    // Round 21 Finding #1: Unicode case aliases (e.g. Greek `ς` vs `Σ` on APFS)
                    // must NOT be dropped by a `to_lowercase()` pre-filter after mount retarget!
                    let uni_with_mat = rec_root.join("Maps/UniWithMat");
                    let uni_no_mat = rec_root.join("Maps/UniNoMat");
                    for d in [&uni_with_mat, &uni_no_mat] {
                        let _ = std::fs::create_dir_all(d);
                    }
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        uni_with_mat.join("TRACK-993_ςn.col"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.mat"),
                        uni_with_mat.join("TRACK-993_ςn.mat"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        uni_no_mat.join("track-993_ΣN.col"),
                    )
                    .unwrap();
                    let uni_mount = rec_root.join("Maps/UnicodeMount");
                    let _ = std::fs::remove_file(&uni_mount);
                    symlink(&uni_with_mat, &uni_mount).unwrap();
                    let _ = rec_menu.garage_setup_override_for(
                        &car_sgc,
                        "Maps/UnicodeMount/TRACK-993_ςn",
                        "dry",
                    );
                    std::fs::remove_file(&uni_mount).unwrap();
                    symlink(&uni_no_mat, &uni_mount).unwrap();
                    if uni_mount.join("TRACK-993_ςn.col").is_file() {
                        assert!(
                            rec_menu
                                .garage_setup_override_for(
                                    &car_sgc,
                                    "Maps/UnicodeMount/track-993_ΣN",
                                    "dry",
                                )
                                .is_none(),
                            "Unicode case alias (ς vs Σ) on APFS must NOT authorize Gravel override after mount retarget"
                        );
                    }

                    // Round 21 Finding #2: hard-linked symlink names (`HardSnow.col` hard-linked
                    // to `HardGravel.col`, only `HardSnow.mat` exists) must stay distinct stages!
                    let hl_dir = rec_root.join("Maps/HardLinkSymlinks");
                    let _ = std::fs::create_dir_all(&hl_dir);
                    let shared_geom = hl_dir.join("shared_geom.col");
                    std::fs::copy(game_root.join("Maps/track-13_O.col"), &shared_geom).unwrap();
                    let hl_snow_col = hl_dir.join("HardSnow.col");
                    let hl_gravel_col = hl_dir.join("HardGravel.col");
                    let _ = std::fs::remove_file(&hl_snow_col);
                    let _ = std::fs::remove_file(&hl_gravel_col);
                    symlink(&shared_geom, &hl_snow_col).unwrap();
                    if std::fs::hard_link(&hl_snow_col, &hl_gravel_col).is_ok() {
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.mat"),
                            hl_dir.join("HardSnow.mat"),
                        )
                        .unwrap();
                        let _ = rec_menu.garage_setup_override_for(
                            &car_sgc,
                            "Maps/HardLinkSymlinks/HardSnow",
                            "dry",
                        );
                        assert!(
                            matches!(
                                rec_menu.garage_setup_override_for(
                                    &car_sgc,
                                    "Maps/HardLinkSymlinks/HardGravel",
                                    "dry",
                                ),
                                Some(super::LaunchSetupOverride::Garage {
                                    surface: rbr_physics::StageSurface::Gravel,
                                    ..
                                })
                            ),
                            "hard-linked symlink HardGravel.col must remain distinct from HardSnow.col"
                        );

                        // Round 22: Unicode case alias (`TRACK-993_ςn` vs `track-993_ΣN`) and
                        // NFC/NFD (`Track_é` vs `Track_e\u{0301}`) on hard-linked `.col` symlinks
                        // must inherit recorded Snow expectation while keeping unrelated hard-linked
                        // `GravelLink.col` (and `GRAVELLINK`) distinct!
                        let hl_uni_col = hl_dir.join("TRACK-993_ςn.col");
                        let hl_uni_other = hl_dir.join("GravelLink.col");
                        let _ = std::fs::remove_file(&hl_uni_col);
                        let _ = std::fs::remove_file(&hl_uni_other);
                        symlink(&shared_geom, &hl_uni_col).unwrap();
                        if std::fs::hard_link(&hl_uni_col, &hl_uni_other).is_ok() {
                            let hl_uni_mat = hl_dir.join("TRACK-993_ςn.mat");
                            std::fs::copy(game_root.join("Maps/track-13_O.mat"), &hl_uni_mat)
                                .unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/HardLinkSymlinks/TRACK-993_ςn",
                                "dry",
                            );
                            std::fs::remove_file(&hl_uni_mat).unwrap();
                            if hl_dir.join("track-993_ΣN.col").is_file() {
                                assert!(
                                    rec_menu
                                        .garage_setup_override_for(
                                            &car_sgc,
                                            "Maps/HardLinkSymlinks/track-993_ΣN",
                                            "dry",
                                        )
                                        .is_none(),
                                    "Unicode case alias of hard-linked .col symlink must inherit Snow expectation"
                                );
                            }
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/HardLinkSymlinks/GravelLink",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "unrelated hard-linked sibling GravelLink must stay Gravel"
                            );
                            if hl_dir.join("GRAVELLINK.col").is_file() {
                                assert!(
                                    matches!(
                                        rec_menu.garage_setup_override_for(
                                            &car_sgc,
                                            "Maps/HardLinkSymlinks/GRAVELLINK",
                                            "dry",
                                        ),
                                        Some(super::LaunchSetupOverride::Garage {
                                            surface: rbr_physics::StageSurface::Gravel,
                                            ..
                                        })
                                    ),
                                    "case alias of unrelated hard-linked sibling GRAVELLINK must stay Gravel"
                                );
                            }
                        }

                        // NFC/NFD (`Track_é` vs `Track_e\u{0301}`) on hard-linked `.col` symlinks:
                        let hl_nfc_col = hl_dir.join("Track_\u{00e9}.col");
                        let hl_nfc_other = hl_dir.join("GravelNfc.col");
                        let _ = std::fs::remove_file(&hl_nfc_col);
                        let _ = std::fs::remove_file(&hl_nfc_other);
                        symlink(&shared_geom, &hl_nfc_col).unwrap();
                        if std::fs::hard_link(&hl_nfc_col, &hl_nfc_other).is_ok() {
                            let hl_nfc_mat = hl_dir.join("Track_\u{00e9}.mat");
                            std::fs::copy(game_root.join("Maps/track-13_O.mat"), &hl_nfc_mat)
                                .unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/HardLinkSymlinks/Track_\u{00e9}",
                                "dry",
                            );
                            std::fs::remove_file(&hl_nfc_mat).unwrap();
                            if hl_dir.join("Track_e\u{0301}.col").is_file() {
                                assert!(
                                    rec_menu
                                        .garage_setup_override_for(
                                            &car_sgc,
                                            "Maps/HardLinkSymlinks/Track_e\u{0301}",
                                            "dry",
                                        )
                                        .is_none(),
                                    "NFD alias of NFC hard-linked .col symlink must inherit Snow expectation"
                                );
                            }
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/HardLinkSymlinks/GravelNfc",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "unrelated hard-linked sibling GravelNfc must stay Gravel"
                            );
                        }

                        // Round 23 Finding #1: reverse NFC/NFD direction (record Snow through NFD
                        // `TrackRev_e\u{0301}` first, remove `.mat`, then query exact NFC `TrackRev_é`!)
                        let hl_rev_col = hl_dir.join("TrackRev_\u{00e9}.col");
                        let hl_rev_other = hl_dir.join("GravelRevNfc.col");
                        let _ = std::fs::remove_file(&hl_rev_col);
                        let _ = std::fs::remove_file(&hl_rev_other);
                        symlink(&shared_geom, &hl_rev_col).unwrap();
                        if std::fs::hard_link(&hl_rev_col, &hl_rev_other).is_ok()
                            && hl_dir.join("TrackRev_e\u{0301}.col").is_file()
                        {
                            let hl_rev_mat = hl_dir.join("TrackRev_\u{00e9}.mat");
                            std::fs::copy(game_root.join("Maps/track-13_O.mat"), &hl_rev_mat)
                                .unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/HardLinkSymlinks/TrackRev_e\u{0301}",
                                "dry",
                            );
                            std::fs::remove_file(&hl_rev_mat).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/HardLinkSymlinks/TrackRev_\u{00e9}",
                                        "dry",
                                    )
                                    .is_none(),
                                "recording via NFD TrackRev_e\\u0301 must block exact NFC TrackRev_é after .mat removal"
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/HardLinkSymlinks/GravelRevNfc",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "unrelated sibling GravelRevNfc must remain Gravel"
                            );
                        }

                        // Round 23 Finding #2: `Track_I` vs dotless `Track_ı` (`U+0131`) — APFS
                        // keeps them distinct! Recording Snow through `track_i` (or `track_i_e\u{0301}`)
                        // must bind to `Track_I` (NOT conflate with `Track_ı`), block `Track_I` after
                        // `.mat` removal, and keep distinct `Track_ı` as Gravel!
                        let hl_i_col = hl_dir.join("Track_I_\u{00e9}.col");
                        let hl_dotless_col = hl_dir.join("Track_\u{0131}_\u{00e9}.col");
                        let _ = std::fs::remove_file(&hl_i_col);
                        let _ = std::fs::remove_file(&hl_dotless_col);
                        symlink(&shared_geom, &hl_i_col).unwrap();
                        if std::fs::hard_link(&hl_i_col, &hl_dotless_col).is_ok()
                            && hl_dir.join("track_i_e\u{0301}.col").is_file()
                        {
                            let hl_i_mat = hl_dir.join("Track_I_\u{00e9}.mat");
                            std::fs::copy(game_root.join("Maps/track-13_O.mat"), &hl_i_mat)
                                .unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/HardLinkSymlinks/track_i_e\u{0301}",
                                "dry",
                            );
                            std::fs::remove_file(&hl_i_mat).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/HardLinkSymlinks/Track_I_\u{00e9}",
                                        "dry",
                                    )
                                    .is_none(),
                                "recording via track_i_e\\u0301 must block Track_I_é after .mat removal"
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/HardLinkSymlinks/Track_\u{0131}_\u{00e9}",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "distinct dotless Track_ı_é sibling must remain Gravel"
                            );
                        }

                        // Round 24 Finding #1: differently-cased hard-linked `.col` symlink
                        // (`RealPort/Track_portable.col`) + regular `.mat` (`RealPort/TRACK_PORTABLE.mat`)
                        // observed through `Maps/ActivePort -> RealPort`. Removing both `ActivePort`
                        // and `TRACK_PORTABLE.mat`, then querying `Maps/RealPort/Track_portable`,
                        // must STILL honor the recorded Snow expectation!
                        let real_port = rec_root.join("Maps/RealPort");
                        let _ = std::fs::create_dir_all(&real_port);
                        let port_col = real_port.join("Track_portable.col");
                        let port_other = real_port.join("OtherPort.col");
                        let _ = std::fs::remove_file(&port_col);
                        let _ = std::fs::remove_file(&port_other);
                        symlink(&shared_geom, &port_col).unwrap();
                        if std::fs::hard_link(&port_col, &port_other).is_ok()
                            && real_port.join("TRACK_PORTABLE.col").is_file()
                        {
                            let port_mat = real_port.join("TRACK_PORTABLE.mat");
                            std::fs::copy(game_root.join("Maps/track-13_O.mat"), &port_mat)
                                .unwrap();
                            let active_port = rec_root.join("Maps/ActivePort");
                            let _ = std::fs::remove_file(&active_port);
                            symlink(&real_port, &active_port).unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/ActivePort/Track_portable",
                                "dry",
                            );
                            std::fs::remove_file(&active_port).unwrap();
                            std::fs::remove_file(&port_mat).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/RealPort/Track_portable",
                                        "dry",
                                    )
                                    .is_none(),
                                "differently-cased .col/.mat must preserve .col key after symlink and .mat removal"
                            );
                        }

                        // Round 24/25/28 non-BMP Deseret case fold (`𐐀` U+10400 vs `𐐨` U+10428)
                        // on hard-linked symlinks + mount-retarget archive isolation:
                        // (a) Observing `DesSnow` must NOT block unrelated `Track_𐐨` alias of `Track_𐐀.col`.
                        // (b) Observing `DesMount/Track_𐐨` (`DesMount -> DeseretOld`, Snow) and
                        //     retargeting `DesMount -> DeseretNow` (unrelated Gravel stage with
                        //     hard-linked `Track_𐐀.col`, no `.mat`):
                        //     - Querying the observed route `Maps/DesMount/Track_𐐀` (Deseret case
                        //       alias of `Track_𐐨` on the same symlink route) must STILL fail closed;
                        //     - Querying the untouched unrelated Gravel stage directly at
                        //       `Maps/DeseretNow/Track_𐐀` must stay Gravel (no contamination);
                        //     - Removing `DeseretOld/Track_𐐨.mat` while `DeseretOld` stays its
                        //       original physical directory still blocks `Maps/DeseretOld/Track_𐐀`.
                        let des_dir = rec_root.join("Maps/DeseretHard");
                        let des_now = rec_root.join("Maps/DeseretNow");
                        for d in [&des_dir, &des_now] {
                            let _ = std::fs::create_dir_all(d);
                        }
                        let des_gravel_col = des_dir.join("Track_\u{10400}.col");
                        let des_snow_col = des_dir.join("DesSnow.col");
                        let _ = std::fs::remove_file(&des_gravel_col);
                        let _ = std::fs::remove_file(&des_snow_col);
                        symlink(&shared_geom, &des_gravel_col).unwrap();
                        if std::fs::hard_link(&des_gravel_col, &des_snow_col).is_ok()
                            && des_dir.join("Track_\u{10428}.col").is_file()
                        {
                            let des_snow_mat = des_dir.join("DesSnow.mat");
                            std::fs::copy(game_root.join("Maps/track-13_O.mat"), &des_snow_mat)
                                .unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/DeseretHard/DesSnow",
                                "dry",
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/DeseretHard/Track_\u{10428}",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "Deseret alias Track_𐐨 of unrelated Gravel hard-link must stay Gravel"
                            );
                        }
                        let des_old = rec_root.join("Maps/DeseretOld");
                        let _ = std::fs::create_dir_all(&des_old);
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.col"),
                            des_old.join("Track_\u{10428}.col"),
                        )
                        .unwrap();
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.mat"),
                            des_old.join("Track_\u{10428}.mat"),
                        )
                        .unwrap();
                        let des_now_col = des_now.join("Track_\u{10400}.col");
                        let des_now_other = des_now.join("DesNowOther.col");
                        let _ = std::fs::remove_file(&des_now_col);
                        let _ = std::fs::remove_file(&des_now_other);
                        symlink(&shared_geom, &des_now_col).unwrap();
                        if std::fs::hard_link(&des_now_col, &des_now_other).is_ok()
                            && des_now.join("Track_\u{10428}.col").is_file()
                        {
                            let des_mount = rec_root.join("Maps/DesMount");
                            let _ = std::fs::remove_file(&des_mount);
                            symlink(&des_old, &des_mount).unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/DesMount/Track_\u{10428}",
                                "dry",
                            );
                            std::fs::remove_file(&des_mount).unwrap();
                            symlink(&des_now, &des_mount).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/DesMount/Track_\u{10400}",
                                        "dry",
                                    )
                                    .is_none(),
                                "retargeting DesMount to hard-linked Track_𐐀 must still fail closed on the observed route DesMount/Track_𐐀"
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/DeseretNow/Track_\u{10400}",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "retargeting DesMount must NOT contaminate the untouched unrelated Gravel stage DeseretNow/Track_𐐀"
                            );
                            std::fs::remove_file(des_old.join("Track_\u{10428}.mat")).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/DeseretOld/Track_\u{10400}",
                                        "dry",
                                    )
                                    .is_none(),
                                "removing .mat from original physical DeseretOld must still fail closed on Deseret alias DeseretOld/Track_𐐀"
                            );
                        }

                        // Round 25 Finding #1: Cyrillic rounded ve `ᲀ` (U+1C80) vs `В` (U+0412)
                        // on hard-linked symlinks (both Snow expectation retention AND unrelated
                        // Gravel hard-link isolation).
                        let cyr_dir = rec_root.join("Maps/CyrillicReal");
                        let _ = std::fs::create_dir_all(&cyr_dir);
                        let cyr_col = cyr_dir.join("Track_\u{0412}.col");
                        let cyr_other = cyr_dir.join("CyrOther.col");
                        let _ = std::fs::remove_file(&cyr_col);
                        let _ = std::fs::remove_file(&cyr_other);
                        symlink(&shared_geom, &cyr_col).unwrap();
                        if std::fs::hard_link(&cyr_col, &cyr_other).is_ok()
                            && cyr_dir.join("Track_\u{1C80}.col").is_file()
                        {
                            let cyr_mat = cyr_dir.join("TRACK_\u{0432}.mat");
                            std::fs::copy(game_root.join("Maps/track-13_O.mat"), &cyr_mat)
                                .unwrap();
                            let cyr_active = rec_root.join("Maps/CyrillicActive");
                            let _ = std::fs::remove_file(&cyr_active);
                            symlink(&cyr_dir, &cyr_active).unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/CyrillicActive/Track_\u{1C80}",
                                "dry",
                            );
                            std::fs::remove_file(&cyr_active).unwrap();
                            std::fs::remove_file(&cyr_mat).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/CyrillicReal/Track_\u{0412}",
                                        "dry",
                                    )
                                    .is_none(),
                                "Cyrillic ᲀ -> В expectation must survive symlink + .mat removal"
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/CyrillicReal/CyrOther",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "unrelated hard-linked CyrOther must remain Gravel"
                            );
                        }
                        // Also test the aliased Cyrillic Gravel query (hard-link `CyrGravel_ᲀ.col`
                        // to `CyrSnow2.col`, observe `CyrSnow2` with `.mat`, then query `CyrGravel_В`
                        // — fails on the old comparator without Cyrillic ᲀ/В folding!).
                        let cyr_gravel_col = cyr_dir.join("CyrGravel_\u{1C80}.col");
                        let cyr_snow2_col = cyr_dir.join("CyrSnow2.col");
                        let _ = std::fs::remove_file(&cyr_gravel_col);
                        let _ = std::fs::remove_file(&cyr_snow2_col);
                        symlink(&shared_geom, &cyr_gravel_col).unwrap();
                        if std::fs::hard_link(&cyr_gravel_col, &cyr_snow2_col).is_ok()
                            && cyr_dir.join("CyrGravel_\u{0412}.col").is_file()
                        {
                            let cyr_snow2_mat = cyr_dir.join("CyrSnow2.mat");
                            std::fs::copy(game_root.join("Maps/track-13_O.mat"), &cyr_snow2_mat)
                                .unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/CyrillicReal/CyrSnow2",
                                "dry",
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/CyrillicReal/CyrGravel_\u{0412}",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "aliased Cyrillic Gravel query CyrGravel_В must stay Gravel"
                            );
                        }

                        // Round 25 Finding #2: ASCII case-only rename of regular `.col` file
                        // (`RealRename/Track_portable.col` -> `RealRename/track_Portable.col`)
                        // after removing the observed symlink `ActiveRename` and `.mat` sidecar!
                        let real_ren = rec_root.join("Maps/RealRename");
                        let _ = std::fs::create_dir_all(&real_ren);
                        let ren_col = real_ren.join("Track_portable.col");
                        let ren_mat = real_ren.join("TRACK_PORTABLE.mat");
                        std::fs::copy(game_root.join("Maps/track-13_O.col"), &ren_col).unwrap();
                        std::fs::copy(game_root.join("Maps/track-13_O.mat"), &ren_mat).unwrap();
                        if real_ren.join("track_Portable.col").is_file() {
                            let active_ren = rec_root.join("Maps/ActiveRename");
                            let _ = std::fs::remove_file(&active_ren);
                            symlink(&real_ren, &active_ren).unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/ActiveRename/Track_portable",
                                "dry",
                            );
                            std::fs::rename(&ren_col, real_ren.join("track_Portable.col"))
                                .unwrap();
                            std::fs::remove_file(&active_ren).unwrap();
                            std::fs::remove_file(&ren_mat).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/RealRename/track_Portable",
                                        "dry",
                                    )
                                    .is_none(),
                                "case-only rename Track_portable.col -> track_Portable.col after Active symlink & .mat removal must STILL block Gravel override"
                            );
                        }

                        // Round 26 Finding: moving an observed historical target dir aside and
                        // replacing its old path with a symlink to an UNRELATED Gravel stage must
                        // NOT block the unrelated Gravel stage (for classic, BTB, or classic->BTB)!
                        let storage_real = rec_root.join("StageStorage/RealHist");
                        let storage_aside = rec_root.join("StageStorage/RealHistAside");
                        let unrelated_hist = rec_root.join("Maps/UnrelatedHist");
                        let _ = std::fs::remove_dir_all(&storage_aside);
                        for d in [&storage_real, &unrelated_hist] {
                            let _ = std::fs::create_dir_all(d);
                        }
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.col"),
                            storage_real.join("Track_hist.col"),
                        )
                        .unwrap();
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.mat"),
                            storage_real.join("Track_hist.mat"),
                        )
                        .unwrap();
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.col"),
                            unrelated_hist.join("Track_hist.col"),
                        )
                        .unwrap();
                        let active_hist = rec_root.join("Maps/ActiveHist");
                        let _ = std::fs::remove_file(&active_hist);
                        symlink(&storage_real, &active_hist).unwrap();
                        let _ = rec_menu.garage_setup_override_for(
                            &car_sgc,
                            "Maps/ActiveHist/Track_hist",
                            "dry",
                        );
                        std::fs::remove_file(&active_hist).unwrap();
                        std::fs::remove_file(storage_real.join("Track_hist.mat")).unwrap();
                        std::fs::rename(&storage_real, &storage_aside).unwrap();
                        symlink(&unrelated_hist, &storage_real).unwrap();
                        assert!(
                            matches!(
                                rec_menu.garage_setup_override_for(
                                    &car_sgc,
                                    "Maps/UnrelatedHist/Track_hist",
                                    "dry",
                                ),
                                Some(super::LaunchSetupOverride::Garage {
                                    surface: rbr_physics::StageSurface::Gravel,
                                    ..
                                })
                            ),
                            "replacing moved historical RealHist dir with symlink to UnrelatedHist must NOT block UnrelatedHist Gravel override"
                        );
                        assert!(
                            matches!(
                                rec_menu.garage_setup_override_for(
                                    &car_sgc,
                                    "StageStorage/RealHist/Track_hist",
                                    "dry",
                                ),
                                Some(super::LaunchSetupOverride::Garage {
                                    surface: rbr_physics::StageSurface::Gravel,
                                    ..
                                })
                            ),
                            "querying UnrelatedHist through replacement symlink at moved historical RealHist path must NOT hit fast-set historical key"
                        );
                        // Also verify classic stem with extensionless symlink to an unrelated
                        // no-track.ini BTB stage does NOT block the unrelated BTB stage!
                        let shipped_bareyo = game_root.join("RX_CONTENT/Tracks/Bareyo");
                        if shipped_bareyo.join("objectlist.ini").is_file() {
                            let unrel_btb = rec_root.join("RX_CONTENT/Tracks/UnrelatedBtbNoIni");
                            let _ = std::fs::create_dir_all(&unrel_btb);
                            for f in ["objectlist.ini", "materials.ini"] {
                                if shipped_bareyo.join(f).is_file() {
                                    std::fs::copy(shipped_bareyo.join(f), unrel_btb.join(f))
                                        .unwrap();
                                }
                            }
                            let classic_to_btb_dir = rec_root.join("Maps/ClassicToBtb");
                            let _ = std::fs::create_dir_all(&classic_to_btb_dir);
                            std::fs::copy(
                                game_root.join("Maps/track-13_O.col"),
                                classic_to_btb_dir.join("StageX.col"),
                            )
                            .unwrap();
                            std::fs::copy(
                                game_root.join("Maps/track-13_O.mat"),
                                classic_to_btb_dir.join("StageX.mat"),
                            )
                            .unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/ClassicToBtb/StageX",
                                "dry",
                            );
                            let _ = std::fs::remove_file(classic_to_btb_dir.join("StageX"));
                            symlink(&unrel_btb, classic_to_btb_dir.join("StageX")).unwrap();
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "UnrelatedBtbNoIni",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "classic stage redirected via extensionless symlink to UnrelatedBtbNoIni must NOT block UnrelatedBtbNoIni Gravel override"
                            );

                            // Also verify BTB historical snapshot moved aside and replaced by a
                            // symlink to UnrelatedBtbNoIni does NOT block UnrelatedBtbNoIni!
                            let old_btb = rec_root.join("StageStorage/OldBtbHist");
                            let old_btb_aside = rec_root.join("StageStorage/OldBtbHistAside");
                            let active_btb = rec_root.join("RX_CONTENT/Tracks/ActiveBtbHist");
                            let _ = std::fs::remove_dir_all(&old_btb_aside);
                            let _ = std::fs::create_dir_all(&old_btb);
                            for f in ["objectlist.ini", "materials.ini"] {
                                if shipped_bareyo.join(f).is_file() {
                                    std::fs::copy(shipped_bareyo.join(f), old_btb.join(f))
                                        .unwrap();
                                }
                            }
                            std::fs::write(old_btb.join("track.ini"), "[INFO]\nphysics=snow\n")
                                .unwrap();
                            let _ = std::fs::remove_file(&active_btb);
                            symlink(&old_btb, &active_btb).unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "RX_CONTENT/Tracks/ActiveBtbHist",
                                "dry",
                            );
                            std::fs::remove_file(&active_btb).unwrap();
                            std::fs::rename(&old_btb, &old_btb_aside).unwrap();
                            symlink(&unrel_btb, &old_btb).unwrap();
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "UnrelatedBtbNoIni",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "replacing moved historical BTB dir with symlink to UnrelatedBtbNoIni must NOT block UnrelatedBtbNoIni Gravel override"
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "StageStorage/OldBtbHist",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "querying UnrelatedBtbNoIni through replacement symlink at moved historical OldBtbHist path must NOT hit fast-set historical key"
                            );
                        }

                        // Verify case-only ancestor directory + filename rename on case-insensitive
                        // volumes STILL blocks Gravel override via historical snapshot chain check.
                        let anc_outer = rec_root.join("StageStorage/AncCaseOuter");
                        let anc_inner = anc_outer.join("InnerCase");
                        let _ = std::fs::create_dir_all(&anc_inner);
                        let anc_col = anc_inner.join("Track_anc.col");
                        let anc_mat = anc_inner.join("Track_anc.mat");
                        std::fs::copy(game_root.join("Maps/track-13_O.col"), &anc_col).unwrap();
                        std::fs::copy(game_root.join("Maps/track-13_O.mat"), &anc_mat).unwrap();
                        let active_anc = rec_root.join("Maps/ActiveAncCase");
                        let _ = std::fs::remove_file(&active_anc);
                        symlink(&anc_inner, &active_anc).unwrap();
                        let _ = rec_menu.garage_setup_override_for(
                            &car_sgc,
                            "Maps/ActiveAncCase/Track_anc",
                            "dry",
                        );
                        if anc_inner.join("track_anc.col").is_file() {
                            std::fs::remove_file(&active_anc).unwrap();
                            std::fs::remove_file(&anc_mat).unwrap();
                            let anc_tmp_col = anc_inner.join("tmp_anc.col");
                            let anc_ren_col = anc_inner.join("track_Anc.col");
                            std::fs::rename(&anc_col, &anc_tmp_col).unwrap();
                            std::fs::rename(&anc_tmp_col, &anc_ren_col).unwrap();
                            let anc_tmp_outer = rec_root.join("StageStorage/anc_case_tmp");
                            let anc_low_outer = rec_root.join("StageStorage/anccaseouter");
                            std::fs::rename(&anc_outer, &anc_tmp_outer).unwrap();
                            std::fs::rename(&anc_tmp_outer, &anc_low_outer).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "StageStorage/anccaseouter/InnerCase/track_Anc",
                                        "dry",
                                    )
                                    .is_none(),
                                "ancestor directory + filename case-only rename after symlink & .mat removal must STILL block Gravel override"
                            );
                        }

                        // Round 28 Findings #1 & #2:
                        // 1. Keeping an observed alias (`ActiveKeep -> Storage/ArchivedKeep`) while
                        //    `ArchivedKeep` is moved aside and replaced with a symlink to an
                        //    unrelated Gravel stage must still fail closed on `ActiveKeep` while
                        //    keeping BOTH the unrelated stage's own path and the replaced path
                        //    authorized for Gravel (classic AND BTB, plus cataloged BTB direct).
                        let keep_arch_c = rec_root.join("StageStorage/ArchivedKeepC");
                        let keep_aside_c = rec_root.join("StageStorage/ArchivedKeepCAside");
                        let keep_unrel_c = rec_root.join("StageStorage/UnrelatedKeepC");
                        let _ = std::fs::remove_dir_all(&keep_aside_c);
                        for d in [&keep_arch_c, &keep_unrel_c] {
                            let _ = std::fs::create_dir_all(d);
                        }
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.col"),
                            keep_arch_c.join("TrackKeep.col"),
                        )
                        .unwrap();
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.mat"),
                            keep_arch_c.join("TrackKeep.mat"),
                        )
                        .unwrap();
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.col"),
                            keep_unrel_c.join("TrackKeep.col"),
                        )
                        .unwrap();
                        let active_keep_c = rec_root.join("Maps/ActiveKeepC");
                        let _ = std::fs::remove_file(&active_keep_c);
                        symlink(&keep_arch_c, &active_keep_c).unwrap();
                        let _ = rec_menu.garage_setup_override_for(
                            &car_sgc,
                            "Maps/ActiveKeepC/TrackKeep",
                            "dry",
                        );
                        std::fs::remove_file(keep_arch_c.join("TrackKeep.mat")).unwrap();
                        std::fs::rename(&keep_arch_c, &keep_aside_c).unwrap();
                        symlink(&keep_unrel_c, &keep_arch_c).unwrap();
                        assert!(
                            rec_menu
                                .garage_setup_override_for(
                                    &car_sgc,
                                    "Maps/ActiveKeepC/TrackKeep",
                                    "dry",
                                )
                                .is_none(),
                            "kept observed classic alias ActiveKeepC/TrackKeep must still fail closed"
                        );
                        for ok_spec in [
                            "StageStorage/UnrelatedKeepC/TrackKeep",
                            "StageStorage/ArchivedKeepC/TrackKeep",
                        ] {
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(&car_sgc, ok_spec, "dry"),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "kept classic alias must NOT poison unrelated Gravel stage via {ok_spec}"
                            );
                        }

                        if shipped_bareyo.join("objectlist.ini").is_file() {
                            let keep_arch_b = rec_root.join("StageStorage/ArchivedKeepB");
                            let keep_aside_b = rec_root.join("StageStorage/ArchivedKeepBAside");
                            let keep_unrel_b = rec_root.join("StageStorage/UnrelatedKeepB");
                            let _ = std::fs::remove_dir_all(&keep_aside_b);
                            for d in [&keep_arch_b, &keep_unrel_b] {
                                let _ = std::fs::create_dir_all(d);
                                for f in ["objectlist.ini", "materials.ini"] {
                                    if shipped_bareyo.join(f).is_file() {
                                        std::fs::copy(shipped_bareyo.join(f), d.join(f)).unwrap();
                                    }
                                }
                            }
                            std::fs::write(
                                keep_arch_b.join("track.ini"),
                                "[INFO]\nphysics=snow\n",
                            )
                            .unwrap();
                            let active_keep_b = rec_root.join("RX_CONTENT/Tracks/ActiveKeepB");
                            let _ = std::fs::remove_file(&active_keep_b);
                            symlink(&keep_arch_b, &active_keep_b).unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "RX_CONTENT/Tracks/ActiveKeepB",
                                "dry",
                            );
                            std::fs::remove_file(keep_arch_b.join("track.ini")).unwrap();
                            std::fs::rename(&keep_arch_b, &keep_aside_b).unwrap();
                            symlink(&keep_unrel_b, &keep_arch_b).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "RX_CONTENT/Tracks/ActiveKeepB",
                                        "dry",
                                    )
                                    .is_none(),
                                "kept observed BTB alias ActiveKeepB must still fail closed"
                            );
                            for ok_spec in [
                                "StageStorage/UnrelatedKeepB",
                                "StageStorage/ArchivedKeepB",
                            ] {
                                assert!(
                                    matches!(
                                        rec_menu.garage_setup_override_for(
                                            &car_sgc,
                                            ok_spec,
                                            "dry",
                                        ),
                                        Some(super::LaunchSetupOverride::Garage {
                                            surface: rbr_physics::StageSurface::Gravel,
                                            ..
                                        })
                                    ),
                                    "kept BTB alias must NOT poison unrelated Gravel BTB stage via {ok_spec}"
                                );
                            }

                            // 2. Dotted BTB alias (`Route.v2 -> Archive`) removed while `Archive` is
                            //    repointed at BTB `Route/` beside classic `Route.col` must NEVER
                            //    reinterpret the vanished `Route.v2` through `Route.col`.
                            let dot_arch = rec_root.join("StageStorage/DotBtbArch");
                            let dot_aside = rec_root.join("StageStorage/DotBtbArchAside");
                            let dot_sib = rec_root.join("RX_CONTENT/Tracks/DotRoute");
                            let dot_obs = rec_root.join("RX_CONTENT/Tracks/DotRoute.v2");
                            let _ = std::fs::remove_dir_all(&dot_aside);
                            let _ = std::fs::remove_file(&dot_obs);
                            for d in [&dot_arch, &dot_sib] {
                                let _ = std::fs::create_dir_all(d);
                                for f in ["objectlist.ini", "materials.ini"] {
                                    if shipped_bareyo.join(f).is_file() {
                                        std::fs::copy(shipped_bareyo.join(f), d.join(f)).unwrap();
                                    }
                                }
                            }
                            std::fs::write(dot_arch.join("track.ini"), "[INFO]\nphysics=snow\n")
                                .unwrap();
                            std::fs::copy(
                                game_root.join("Maps/track-13_O.col"),
                                dot_sib.with_extension("col"),
                            )
                            .unwrap();
                            symlink(&dot_arch, &dot_obs).unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "RX_CONTENT/Tracks/DotRoute.v2",
                                "dry",
                            );
                            std::fs::remove_file(&dot_obs).unwrap();
                            std::fs::remove_file(dot_arch.join("track.ini")).unwrap();
                            std::fs::rename(&dot_arch, &dot_aside).unwrap();
                            symlink(&dot_sib, &dot_arch).unwrap();
                            for ok_spec in [
                                "RX_CONTENT/Tracks/DotRoute",
                                "StageStorage/DotBtbArch",
                            ] {
                                assert!(
                                    matches!(
                                        rec_menu.garage_setup_override_for(
                                            &car_sgc,
                                            ok_spec,
                                            "dry",
                                        ),
                                        Some(super::LaunchSetupOverride::Garage {
                                            surface: rbr_physics::StageSurface::Gravel,
                                            ..
                                        })
                                    ),
                                    "vanished dotted BTB route DotRoute.v2 must NOT reinterpret through DotRoute.col and block {ok_spec}"
                                );
                            }

                            // 3. Directly observed/cataloged BTB folder moved aside and replaced by
                            //    a symlink to an unrelated Gravel BTB folder must still fail closed
                            //    on the old direct spelling while leaving the unrelated folder's
                            //    own path authorized for Gravel.
                            let cat_arch = rec_root.join("RX_CONTENT/Tracks/ArchivedCatBtb");
                            let cat_aside = rec_root.join("StageStorage/ArchivedCatBtbAside");
                            let cat_gen = rec_root.join("RX_CONTENT/Tracks/GenuineCatBtb");
                            let _ = std::fs::remove_dir_all(&cat_aside);
                            for d in [&cat_arch, &cat_gen] {
                                let _ = std::fs::create_dir_all(d);
                                for f in ["objectlist.ini", "materials.ini"] {
                                    if shipped_bareyo.join(f).is_file() {
                                        std::fs::copy(shipped_bareyo.join(f), d.join(f)).unwrap();
                                    }
                                }
                            }
                            std::fs::write(cat_arch.join("track.ini"), "[INFO]\nphysics=snow\n")
                                .unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "RX_CONTENT/Tracks/ArchivedCatBtb",
                                "dry",
                            );
                            std::fs::remove_file(cat_arch.join("track.ini")).unwrap();
                            std::fs::rename(&cat_arch, &cat_aside).unwrap();
                            symlink(&cat_gen, &cat_arch).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "RX_CONTENT/Tracks/ArchivedCatBtb",
                                        "dry",
                                    )
                                    .is_none(),
                                "directly observed ArchivedCatBtb spelling must still fail closed"
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "RX_CONTENT/Tracks/GenuineCatBtb",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "directly observed ArchivedCatBtb replaced by symlink must NOT contaminate GenuineCatBtb direct path"
                            );

                            // Round 29 Finding #3 (BTB): replacing `symlink/..` (`Maps/JumpBtb`)
                            // with a real directory must still fail closed on `Maps/JumpBtb/../TrackBtb`
                            // while leaving the untouched separate `Maps/TrackBtb` authorized for Gravel.
                            let jump_btb_snow = rec_root.join("StageStorage/JumpBtbSnow/TrackBtb");
                            let jump_btb_branch = rec_root.join("StageStorage/JumpBtbSnow/Branch");
                            let jump_btb_gravel = rec_root.join("Maps/TrackBtb");
                            let jump_btb_link = rec_root.join("Maps/JumpBtb");
                            let _ = std::fs::remove_dir_all(&jump_btb_link);
                            let _ = std::fs::remove_file(&jump_btb_link);
                            let _ = std::fs::create_dir_all(&jump_btb_branch);
                            for d in [&jump_btb_snow, &jump_btb_gravel] {
                                let _ = std::fs::create_dir_all(d);
                                for f in ["objectlist.ini", "materials.ini"] {
                                    if shipped_bareyo.join(f).is_file() {
                                        std::fs::copy(shipped_bareyo.join(f), d.join(f)).unwrap();
                                    }
                                }
                            }
                            std::fs::write(
                                jump_btb_snow.join("track.ini"),
                                "[INFO]\nphysics=snow\n",
                            )
                            .unwrap();
                            symlink(&jump_btb_branch, &jump_btb_link).unwrap();
                            let _ = rec_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/JumpBtb/../TrackBtb",
                                "dry",
                            );
                            std::fs::remove_file(&jump_btb_link).unwrap();
                            std::fs::create_dir(&jump_btb_link).unwrap();
                            assert!(
                                rec_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/JumpBtb/../TrackBtb",
                                        "dry",
                                    )
                                    .is_none(),
                                "exact observed Maps/JumpBtb/../TrackBtb route must fail closed after JumpBtb becomes a real dir"
                            );
                            assert!(
                                matches!(
                                    rec_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "Maps/TrackBtb",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "replacing symlink/.. JumpBtb with real dir must NOT block separate Gravel BTB Maps/TrackBtb"
                            );
                        }

                        // Round 29 Finding #3 (classic): replacing `symlink/..` (`Maps/JumpCls`)
                        // with a real directory must fail closed on `Maps/JumpCls/../TrackCls`
                        // while leaving the untouched separate `Maps/TrackCls` authorized for Gravel.
                        let jump_cls_root = rec_root.join("StageStorage/JumpClsSnow");
                        let jump_cls_branch = jump_cls_root.join("Branch");
                        let jump_cls_link = rec_root.join("Maps/JumpCls");
                        let _ = std::fs::remove_dir_all(&jump_cls_link);
                        let _ = std::fs::remove_file(&jump_cls_link);
                        let _ = std::fs::create_dir_all(&jump_cls_branch);
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.col"),
                            jump_cls_root.join("TrackCls.col"),
                        )
                        .unwrap();
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.mat"),
                            jump_cls_root.join("TrackCls.mat"),
                        )
                        .unwrap();
                        std::fs::copy(
                            game_root.join("Maps/track-13_O.col"),
                            rec_root.join("Maps/TrackCls.col"),
                        )
                        .unwrap();
                        symlink(&jump_cls_branch, &jump_cls_link).unwrap();
                        let _ = rec_menu.garage_setup_override_for(
                            &car_sgc,
                            "Maps/JumpCls/../TrackCls",
                            "dry",
                        );
                        std::fs::remove_file(&jump_cls_link).unwrap();
                        std::fs::create_dir(&jump_cls_link).unwrap();
                        assert!(
                            rec_menu
                                .garage_setup_override_for(
                                    &car_sgc,
                                    "Maps/JumpCls/../TrackCls",
                                    "dry",
                                )
                                .is_none(),
                            "exact observed Maps/JumpCls/../TrackCls route must fail closed after JumpCls becomes a real dir"
                        );
                        assert!(
                            matches!(
                                rec_menu.garage_setup_override_for(
                                    &car_sgc,
                                    "Maps/TrackCls",
                                    "dry",
                                ),
                                Some(super::LaunchSetupOverride::Garage {
                                    surface: rbr_physics::StageSurface::Gravel,
                                    ..
                                })
                            ),
                            "replacing symlink/.. JumpCls with real dir must NOT block separate Gravel classic Maps/TrackCls"
                        );

                        // Round 29 Finding #2: relative `game_root` observed via relative spec
                        // must fail closed when queried via the equivalent absolute spec after
                        // repointing the observed symlink alias (classic and BTB), while leaving
                        // the unrelated target's own path authorized for Gravel.
                        if let Ok(cwd) = std::env::current_dir() {
                            let rel_root_rel = std::path::PathBuf::from(format!(
                                "out/test_rel_abs_r30_{}",
                                std::process::id()
                            ));
                            let rel_root_abs = cwd.join(&rel_root_rel);
                            let _ = std::fs::remove_dir_all(&rel_root_rel);
                            let _ = std::fs::remove_dir_all(&rel_root_abs);
                            let _ = std::fs::create_dir_all(rel_root_abs.join("Physics"));
                            let _ = std::fs::create_dir_all(rel_root_abs.join("Maps"));
                            if let Ok(src_vfs) = rbr_formats::vfs::RbrVfs::open_game_root(&game_root)
                                && let Ok(phys_bytes) = src_vfs.read("physics/physics.lsp")
                            {
                                std::fs::write(
                                    rel_root_abs.join("Physics/physics.lsp"),
                                    phys_bytes,
                                )
                                .unwrap();
                            }
                            let car_folder = rec_menu
                                .current_car()
                                .map(|c| c.folder_name.clone())
                                .unwrap_or_default();
                            let dst_car_pack = rel_root_abs.join("Physics").join(&car_folder);
                            let _ = std::fs::create_dir_all(dst_car_pack.join("setups"));
                            for rel_f in [
                                "common.lsp",
                                "gravel.lsp",
                                "r_gravel.lsp",
                                "setups/d_gravel.lsp",
                            ] {
                                std::fs::copy(installed_dir.join(rel_f), dst_car_pack.join(rel_f))
                                    .unwrap();
                            }
                            let dst_sgc = rel_root_abs.join(&car_sgc);
                            if let Some(p) = dst_sgc.parent() {
                                let _ = std::fs::create_dir_all(p);
                            }
                            let _ = std::fs::write(&dst_sgc, []);
                            for ext in ["col", "lbs"] {
                                let rel_stage = format!("Maps/track-4_O.{ext}");
                                std::fs::copy(
                                    game_root.join(&rel_stage),
                                    rel_root_abs.join(&rel_stage),
                                )
                                .unwrap();
                            }
                            let rel_menu = crate::menu::LauncherMenu::new(
                                &rel_root_rel,
                                rel_root_abs.join("saves"),
                                Some("Maps/track-4_O"),
                                Some(&car_sgc),
                                "dry",
                                false,
                                true,
                            );
                            assert!(
                                matches!(
                                    rel_menu.selected_setup_identity(),
                                    Some((_, _, rbr_physics::StageSurface::Gravel))
                                ),
                                "relative-root menu fixture must initialize a verified Gravel setup"
                            );
                            let rel_snow = rel_root_abs.join("StageStorage/RelAbsSnow");
                            let rel_gravel = rel_root_abs.join("StageStorage/RelAbsGravel");
                            let rel_alias = rel_root_abs.join("Maps/RelAbsAlias");
                            for d in [&rel_snow, &rel_gravel] {
                                let _ = std::fs::create_dir_all(d);
                            }
                            std::fs::copy(
                                game_root.join("Maps/track-13_O.col"),
                                rel_snow.join("TrackRA.col"),
                            )
                            .unwrap();
                            std::fs::copy(
                                game_root.join("Maps/track-13_O.mat"),
                                rel_snow.join("TrackRA.mat"),
                            )
                            .unwrap();
                            std::fs::copy(
                                game_root.join("Maps/track-13_O.col"),
                                rel_gravel.join("TrackRA.col"),
                            )
                            .unwrap();
                            symlink(&rel_snow, &rel_alias).unwrap();
                            let _ = rel_menu.garage_setup_override_for(
                                &car_sgc,
                                "Maps/RelAbsAlias/TrackRA",
                                "dry",
                            );
                            std::fs::remove_file(&rel_alias).unwrap();
                            symlink(&rel_gravel, &rel_alias).unwrap();
                            let abs_spec = rel_alias.join("TrackRA");
                            assert!(
                                rel_menu
                                    .garage_setup_override_for(
                                        &car_sgc,
                                        abs_spec.to_str().unwrap(),
                                        "dry",
                                    )
                                    .is_none(),
                                "absolute spelling of observed relative classic symlink route must fail closed after repoint"
                            );
                            assert!(
                                matches!(
                                    rel_menu.garage_setup_override_for(
                                        &car_sgc,
                                        "StageStorage/RelAbsGravel/TrackRA",
                                        "dry",
                                    ),
                                    Some(super::LaunchSetupOverride::Garage {
                                        surface: rbr_physics::StageSurface::Gravel,
                                        ..
                                    })
                                ),
                                "unrelated direct classic StageStorage/RelAbsGravel/TrackRA must remain Gravel"
                            );
                            if shipped_bareyo.join("objectlist.ini").is_file() {
                                let rel_btb_snow = rel_root_abs.join("StageStorage/RelAbsBtbSnow");
                                let rel_btb_gravel =
                                    rel_root_abs.join("StageStorage/RelAbsBtbGravel");
                                let rel_btb_alias = rel_root_abs.join("Maps/RelAbsBtbAlias");
                                for d in [&rel_btb_snow, &rel_btb_gravel] {
                                    let _ = std::fs::create_dir_all(d);
                                    for f in ["objectlist.ini", "materials.ini"] {
                                        if shipped_bareyo.join(f).is_file() {
                                            std::fs::copy(shipped_bareyo.join(f), d.join(f))
                                                .unwrap();
                                        }
                                    }
                                }
                                std::fs::write(
                                    rel_btb_snow.join("track.ini"),
                                    "[INFO]\nphysics=snow\n",
                                )
                                .unwrap();
                                symlink(&rel_btb_snow, &rel_btb_alias).unwrap();
                                let _ = rel_menu.garage_setup_override_for(
                                    &car_sgc,
                                    "Maps/RelAbsBtbAlias",
                                    "dry",
                                );
                                std::fs::remove_file(&rel_btb_alias).unwrap();
                                symlink(&rel_btb_gravel, &rel_btb_alias).unwrap();
                                assert!(
                                    rel_menu
                                        .garage_setup_override_for(
                                            &car_sgc,
                                            rel_btb_alias.to_str().unwrap(),
                                            "dry",
                                        )
                                        .is_none(),
                                    "absolute spelling of observed relative BTB symlink route must fail closed after repoint"
                                );
                                assert!(
                                    matches!(
                                        rel_menu.garage_setup_override_for(
                                            &car_sgc,
                                            "StageStorage/RelAbsBtbGravel",
                                            "dry",
                                        ),
                                        Some(super::LaunchSetupOverride::Garage {
                                            surface: rbr_physics::StageSurface::Gravel,
                                            ..
                                        })
                                    ),
                                    "unrelated direct BTB StageStorage/RelAbsBtbGravel must remain Gravel"
                                );
                            }

                            // Round 30 Finding: valid relative stage paths near macOS `PATH_MAX`
                            // (1,024 bytes) whose anchored absolute spelling exceeds `PATH_MAX`
                            // must still classify BTB and record real `D/..` masks accurately.
                            let extend_rel = |mut p: std::path::PathBuf, target_len: usize| {
                                while p.as_os_str().len() < target_len {
                                    let rem = target_len - p.as_os_str().len();
                                    let seg = if rem == 102 { 99 } else { (rem - 1).min(100) };
                                    p.push("d".repeat(seg));
                                }
                                p
                            };
                            if shipped_bareyo.join("objectlist.ini").is_file() {
                                let long_btb_rel = extend_rel(rel_root_rel.join("Maps"), 1000);
                                if std::fs::create_dir_all(&long_btb_rel).is_ok() {
                                    for f in ["objectlist.ini", "materials.ini"] {
                                        if shipped_bareyo.join(f).is_file() {
                                            std::fs::copy(
                                                shipped_bareyo.join(f),
                                                long_btb_rel.join(f),
                                            )
                                            .unwrap();
                                        }
                                    }
                                    let long_ini = long_btb_rel.join("track.ini");
                                    std::fs::write(&long_ini, "[INFO]\nphysics=snow\n").unwrap();
                                    let long_btb_spec = long_btb_rel
                                        .strip_prefix(&rel_root_rel)
                                        .unwrap()
                                        .to_str()
                                        .unwrap()
                                        .to_owned();
                                    let _ = rel_menu.garage_setup_override_for(
                                        &car_sgc,
                                        &long_btb_spec,
                                        "dry",
                                    );
                                    std::fs::remove_file(&long_ini).unwrap();
                                    assert!(
                                        rel_menu
                                            .garage_setup_override_for(
                                                &car_sgc,
                                                &long_btb_spec,
                                                "dry",
                                            )
                                            .is_none(),
                                        "long relative BTB path near PATH_MAX must retain BTB expectation after removing track.ini"
                                    );
                                }
                            }
                            let long_cls_parent = extend_rel(rel_root_rel.join("Maps/ClsLong"), 994);
                            let long_detour = long_cls_parent.join("D");
                            let long_hop = long_cls_parent.join("Hop");
                            if std::fs::create_dir_all(&long_detour).is_ok() {
                                let lp_snow = rel_root_abs.join("StageStorage/LongSnow");
                                let lp_gravel = rel_root_abs.join("StageStorage/LongGravel");
                                for (dir, with_mat) in [(&lp_snow, true), (&lp_gravel, false)] {
                                    let _ = std::fs::create_dir_all(dir.join("Branch"));
                                    std::fs::copy(
                                        game_root.join("Maps/track-13_O.col"),
                                        dir.join("TrackL.col"),
                                    )
                                    .unwrap();
                                    if with_mat {
                                        std::fs::copy(
                                            game_root.join("Maps/track-13_O.mat"),
                                            dir.join("TrackL.mat"),
                                        )
                                        .unwrap();
                                    }
                                }
                                symlink(lp_snow.join("Branch"), &long_hop).unwrap();
                                let obs_spec = long_cls_parent
                                    .join("D/../Hop/../TrackL")
                                    .strip_prefix(&rel_root_rel)
                                    .unwrap()
                                    .to_str()
                                    .unwrap()
                                    .to_owned();
                                let short_spec = long_cls_parent
                                    .join("Hop/../TrackL")
                                    .strip_prefix(&rel_root_rel)
                                    .unwrap()
                                    .to_str()
                                    .unwrap()
                                    .to_owned();
                                let _ = rel_menu.garage_setup_override_for(
                                    &car_sgc, &obs_spec, "dry",
                                );
                                std::fs::remove_file(&long_hop).unwrap();
                                symlink(lp_gravel.join("Branch"), &long_hop).unwrap();
                                assert!(
                                    rel_menu
                                        .garage_setup_override_for(&car_sgc, &obs_spec, "dry")
                                        .is_none(),
                                    "long relative classic D/../Hop/../TrackL must fail closed after Hop repoint"
                                );
                                assert!(
                                    rel_menu
                                        .garage_setup_override_for(&car_sgc, &short_spec, "dry")
                                        .is_none(),
                                    "long relative classic partial Hop/../TrackL must also fail closed after Hop repoint"
                                );
                                assert!(
                                    matches!(
                                        rel_menu.garage_setup_override_for(
                                            &car_sgc,
                                            "StageStorage/LongGravel/TrackL",
                                            "dry",
                                        ),
                                        Some(super::LaunchSetupOverride::Garage {
                                            surface: rbr_physics::StageSurface::Gravel,
                                            ..
                                        })
                                    ),
                                    "unrelated StageStorage/LongGravel/TrackL must remain Gravel"
                                );
                            }
                            let _ = std::fs::remove_dir_all(&rel_root_rel);
                            let _ = std::fs::remove_dir_all(&rel_root_abs);
                        }
                    }

                    // 4b. Classic stage first observed with a dangling `.mat` symlink must retain
                    //     its explicit-sidecar expectation even after the broken link is removed:
                    //     Hotseat must NOT apply Gravel and Garage must NOT overwrite Gravel save!
                    let dangling_classic_base = rec_root.join("Maps/dangling_classic_snow");
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        dangling_classic_base.with_extension("col"),
                    )
                    .unwrap();
                    let dangling_classic_mat = dangling_classic_base.with_extension("mat");
                    let _ = std::fs::remove_file(&dangling_classic_mat);
                    symlink(
                        rec_root.join("Maps/nonexistent_snow_target.mat"),
                        &dangling_classic_mat,
                    )
                    .unwrap();
                    rec_menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                        spec: "Maps/dangling_classic_snow".to_string(),
                        display_name: "Dangling Classic".to_string(),
                        surface_hint: "GRAVEL".to_string(),
                        length_km: 1.0,
                        kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
                    });
                    let dangling_classic_idx = rec_menu.catalog.stages.len() - 1;
                    rec_menu.selected_stage = dangling_classic_idx;
                    assert!(!rec_menu.reload_setup_for_selected_car());
                    assert!(rec_menu.selected_setup_identity().is_none());
                    // Capture Hotseat on the dangling-mat stage, switch Garage to Gravel, then remove the broken link:
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::Digit2, false);
                    let _ = rec_menu.handle_key(winit::keyboard::KeyCode::KeyH, false);
                    rec_menu.selected_stage = 1; // Gravel `track-4_O`
                    assert!(rec_menu.reload_setup_for_selected_car());
                    assert_eq!(rec_menu.setup_surface, "gravel");
                    std::fs::remove_file(&dangling_classic_mat).unwrap();
                    let dc_hs_cmd = rec_menu.handle_key(winit::keyboard::KeyCode::Enter, false);
                    match dc_hs_cmd {
                        super::MenuCommand::LaunchDrive { setup_override, .. } => {
                            assert!(
                                setup_override.is_none(),
                                "removing dangling classic .mat must NOT authorize Gravel Hotseat override"
                            );
                        }
                        other => panic!("expected dangling classic Hotseat LaunchDrive, got {other:?}"),
                    }
                    rec_menu.open = true;
                    rec_menu.active_hotseat = None;
                    // Returning to that stage in Garage must STILL fail closed (no Gravel load/save!):
                    rec_menu.selected_stage = dangling_classic_idx;
                    assert!(
                        !rec_menu.reload_setup_for_selected_car(),
                        "removing dangling classic .mat must keep Garage failed closed"
                    );
                    assert!(rec_menu.selected_setup_identity().is_none());

                    // 4c. `..` across a symlink (`Maps/Mount/../col_only_alias` where `Mount` ->
                    //     `Outdoor/Branch`) must NOT lexically collapse onto unrelated
                    //     `Maps/col_only_alias` and poison its legitimate `.col`-only Gravel default!
                    let outdoor_root = rec_root.join("Outdoor");
                    let outdoor_branch = outdoor_root.join("Branch");
                    let _ = std::fs::create_dir_all(&outdoor_branch);
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        outdoor_root.join("col_only_alias.col"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.mat"),
                        outdoor_root.join("col_only_alias.mat"),
                    )
                    .unwrap();
                    std::fs::copy(
                        game_root.join("Maps/track-13_O.col"),
                        rec_root.join("Maps/col_only_alias.col"),
                    )
                    .unwrap();
                    let mount_sym = rec_root.join("Maps/Mount");
                    let _ = std::fs::remove_file(&mount_sym);
                    symlink(&outdoor_branch, &mount_sym).unwrap();
                    // Resolve the unrelated `Maps/Mount/../col_only_alias` (which has `.mat` in Outdoor/):
                    rec_menu.selected_stage = 1; // Gravel `track-4_O`
                    assert!(rec_menu.reload_setup_for_selected_car());
                    let _ = rec_menu.garage_setup_override_for(
                        &car_sgc,
                        "Maps/Mount/../col_only_alias",
                        "dry",
                    );
                    // Unrelated genuine `.col`-only `Maps/col_only_alias` MUST still resolve Gravel!
                    rec_menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                        spec: "Maps/col_only_alias".to_string(),
                        display_name: "Col Alias".to_string(),
                        surface_hint: "GRAVEL".to_string(),
                        length_km: 1.0,
                        kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
                    });
                    rec_menu.selected_stage = rec_menu.catalog.stages.len() - 1;
                    assert!(
                        rec_menu.reload_setup_for_selected_car(),
                        "symlink parent-dir `Maps/Mount/../col_only_alias` must NOT poison unrelated `Maps/col_only_alias`"
                    );
                    assert_eq!(rec_menu.setup_surface, "gravel");

                    // 5. BTB stage starting with a dangling `track.ini` symlink must NOT record
                    //    an explicit expectation; repairing it to a valid no-key `[INFO]` INI
                    //    must cleanly recover `DefaultFallback(Gravel)`!
                    let shipped_bareyo = game_root.join("RX_CONTENT/Tracks/Bareyo");
                    if shipped_bareyo.join("objectlist.ini").is_file() {
                        let btb_dangling = rec_root.join("RX_CONTENT/Tracks/DanglingBtb");
                        let _ = std::fs::create_dir_all(&btb_dangling);
                        for f in ["objectlist.ini", "materials.ini"] {
                            if shipped_bareyo.join(f).is_file() {
                                std::fs::copy(shipped_bareyo.join(f), btb_dangling.join(f))
                                    .unwrap();
                            }
                        }
                        let dangling_ini = btb_dangling.join("track.ini");
                        let missing_target = btb_dangling.join("missing_target.ini");
                        let _ = std::fs::remove_file(&dangling_ini);
                        let _ = std::fs::remove_file(&missing_target);
                        symlink(&missing_target, &dangling_ini).unwrap();
                        rec_menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                            spec: "DanglingBtb".to_string(),
                            display_name: "Dangling BTB".to_string(),
                            surface_hint: "GRAVEL".to_string(),
                            length_km: 1.0,
                            kind: rbr_formats::catalog::StageFormatKind::BtbRx,
                        });
                        rec_menu.selected_stage = rec_menu.catalog.stages.len() - 1;
                        assert!(
                            !rec_menu.reload_setup_for_selected_car(),
                            "dangling BTB track.ini must fail closed"
                        );
                        assert!(rec_menu.selected_setup_identity().is_none());
                        // Repair target with valid `[INFO]` and no `physics` key:
                        std::fs::write(&missing_target, b"[INFO]\nname = Dangling BTB\n").unwrap();
                        rec_menu.active_tab = super::MenuTab::Garage;
                        let r_cmd = rec_menu.handle_key(winit::keyboard::KeyCode::KeyR, false);
                        assert!(
                            matches!(r_cmd, super::MenuCommand::ApplyLiveSetup { .. }),
                            "repaired no-key BTB track.ini must recover DefaultFallback(Gravel) on [R]"
                        );
                        assert_eq!(rec_menu.setup_surface, "gravel");
                        assert!(matches!(
                            rec_menu.selected_setup_identity(),
                            Some((_, _, rbr_physics::StageSurface::Gravel))
                        ));
                    }
                }
            }
        }

        // Round 11 Finding #1: Garage redraw (`to_overlay_state`) uses cached stage surface with
        // ZERO per-frame `RbrVfs` reindexing (24 warmed snapshots complete in well under 100 ms,
        // vs ~3000 ms if VFS were reopened per redraw).
        menu.active_tab = super::MenuTab::Garage;
        let _ = menu.to_overlay_state(); // warm
        let t0 = std::time::Instant::now();
        for _ in 0..24 {
            let overlay = menu.to_overlay_state();
            assert!(overlay.panel.is_some());
        }
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        assert!(
            elapsed_ms < 250.0,
            "24 Garage overlay redraws took {elapsed_ms:.1} ms (expected O(1) cached lookup without VFS reindex)"
        );

        // Verify Garage resolves the EXACT same surface as StageCollision::load_stage for stages
        // whose catalog surface_hint disagrees with the real `.mat` dominant surface (track-13..15_O
        // Snow vs GRAVEL hint, track-4_O Gravel vs TARMAC hint).
        let surfaces = rbr_physics::SurfaceDatabase::load_from_vfs(&vfs).unwrap();
        for spec in ["Maps/track-13_O", "Maps/track-14_O", "Maps/track-15_O", "Maps/track-4_O"] {
            if let Some(st_idx) = menu
                .catalog
                .stages
                .iter()
                .position(|s| s.spec.eq_ignore_ascii_case(spec))
            {
                menu.selected_stage = st_idx;
                menu.setup_car_key.clear();
                menu.reload_setup_for_selected_car();
                let stage_base = super::resolve_stage_base(&game_root, spec);
                let real_surf = rbr_physics::StageCollision::load_stage(
                    &stage_base,
                    "dry",
                    "new",
                    surfaces.clone(),
                )
                .unwrap()
                .dominant_surface();
                assert_eq!(
                    menu.setup_surface,
                    real_surf.lsp_stem(),
                    "{spec}: Garage surface '{}' disagreed with real stage surface {:?}",
                    menu.setup_surface,
                    real_surf
                );
            }
        }

        // Championship, Hotseat, and Ghost launches must NOT apply a mismatched Garage surface
        // override (e.g. Garage on Snow `track-13_O` launching Gravel `track-32_M` / `rb_22.gho`),
        // while matching-surface launches DO carry the Garage override and Rally School keeps its
        // authored `Physics/school/*.lsp` override independent of Garage surface.
        if let Some(snow_idx) = menu
            .catalog
            .stages
            .iter()
            .position(|s| s.spec.eq_ignore_ascii_case("Maps/track-13_O"))
        {
            menu.selected_stage = snow_idx;
            menu.setup_car_key.clear();
            menu.reload_setup_for_selected_car();
            assert_eq!(menu.setup_surface, "snow");

            // Championship rally #0 starts on Gravel (`track-32_M`): Snow Garage setup must be omitted.
            menu.active_tab = super::MenuTab::Rally;
            menu.active_campaign = None;
            menu.active_hotseat = None;
            menu.selected_rally_idx = 0;
            let champ_cmd = menu.handle_key(super::KeyCode::Enter, false);
            if let super::MenuCommand::LaunchDrive {
                stage_spec,
                setup_override,
                ..
            } = champ_cmd
            {
                let dest_base = super::resolve_stage_base(&game_root, &stage_spec);
                let dest_surf = rbr_physics::StageCollision::resolve_stage_surface(
                    &dest_base, "dry", "new", &surfaces,
                )
                .unwrap();
                if dest_surf != rbr_physics::StageSurface::Snow {
                    assert!(
                        setup_override.is_none(),
                        "Championship launch to {stage_spec} ({dest_surf:?}) must omit Snow Garage override"
                    );
                }
            } else {
                panic!("expected LaunchDrive from Championship Enter");
            }

            // Hotseat captured on Snow (`track-13_O`), then user switches SingleStage to Gravel (`track-4_O`):
            // launching Hotseat (Snow) while Garage holds Gravel must omit the Gravel Garage override.
            menu.active_campaign = None;
            menu.active_hotseat = None;
            menu.active_tab = super::MenuTab::Rally;
            let _ = menu.handle_key(super::KeyCode::KeyH, false);
            if let Some(gravel_idx) = menu
                .catalog
                .stages
                .iter()
                .position(|s| s.spec.eq_ignore_ascii_case("Maps/track-4_O"))
            {
                menu.selected_stage = gravel_idx;
                menu.setup_car_key.clear();
                menu.reload_setup_for_selected_car();
                assert_eq!(menu.setup_surface, "gravel");
                let hs_cmd = menu.handle_key(super::KeyCode::Enter, false);
                if let super::MenuCommand::LaunchDrive {
                    setup_override, ..
                } = hs_cmd
                {
                    assert!(
                        setup_override.is_none(),
                        "Hotseat Snow destination must omit Gravel Garage override"
                    );
                } else {
                    panic!("expected LaunchDrive from Hotseat Enter");
                }
                menu.active_hotseat = None;
            }

            // Ghost launch helper: Gravel Garage launching Snow `track-13_O` -> None;
            // Gravel Garage launching Gravel `track-22_N` -> Some(LaunchSetupOverride::Garage { Gravel }).
            let car_sgc = menu.current_car().unwrap().sgc_rel_path.clone();
            assert!(
                menu.garage_setup_override_for(&car_sgc, "Maps/track-13_O", "dry")
                    .is_none()
            );
            assert!(matches!(
                menu.garage_setup_override_for(&car_sgc, "Maps/track-22_N", "dry"),
                Some(super::LaunchSetupOverride::Garage {
                    surface: rbr_physics::StageSurface::Gravel,
                    ..
                })
            ));

            // Rally School keeps its authored `Physics/school/*.lsp` override even when Garage is Snow.
            menu.selected_stage = snow_idx;
            menu.setup_car_key.clear();
            menu.reload_setup_for_selected_car();
            menu.active_tab = super::MenuTab::School;
            menu.selected_lesson = 0;
            let school_cmd = menu.handle_key(super::KeyCode::Enter, false);
            if let super::MenuCommand::LaunchDrive {
                setup_override, ..
            } = school_cmd
            {
                assert!(
                    matches!(setup_override, Some(super::LaunchSetupOverride::Authored(_))),
                    "Rally School must keep LaunchSetupOverride::Authored"
                );
            } else {
                panic!("expected LaunchDrive from School Enter");
            }
        }
        let _ = std::fs::remove_dir_all(&saves_dir);
    }

    #[cfg(unix)]
    #[test]
    fn fifo_sidecar_nonblocking_subprocess() {
        const ENV_ROOT: &str = "RBR_FIFO_SUBPROC_ROOT";
        if let Some(root_os) = std::env::var_os(ENV_ROOT) {
            let root = std::path::PathBuf::from(root_os);
            let stage_base = root.join("Maps/fifo_stage");
            let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&root).expect("open fifo root vfs");
            let db = rbr_physics::SurfaceDatabase::load_from_vfs(&vfs).expect("load surface db");
            assert_eq!(
                rbr_physics::StageCollision::resolve_stage_surface_detailed(
                    &stage_base,
                    "dry",
                    "new",
                    &db,
                ),
                None,
                "FIFO .mat must fail closed without blocking"
            );
            assert!(
                rbr_physics::StageCollision::load_stage(&stage_base, "dry", "new", db).is_err(),
                "StageCollision::load_stage on FIFO .mat must return Err without blocking"
            );
            let mut menu = super::LauncherMenu::new(
                &root,
                root.join("saves"),
                None,
                None,
                "dry",
                false,
                true,
            );
            menu.catalog.stages.push(rbr_formats::catalog::CatalogStage {
                spec: "Maps/fifo_stage".to_string(),
                display_name: "FIFO Stage".to_string(),
                surface_hint: "GRAVEL".to_string(),
                length_km: 1.0,
                kind: rbr_formats::catalog::StageFormatKind::ClassicLbs,
            });
            menu.selected_stage = menu.catalog.stages.len() - 1;
            assert!(
                !menu.reload_setup_for_selected_car(),
                "Garage reload on FIFO .mat must fail closed without blocking"
            );
            assert!(menu.selected_setup_identity().is_none());
            return;
        }

        let game_root = std::path::PathBuf::from("../../out/rbr_game");
        if !game_root.join("Maps/track-13_O.col").is_file() {
            return;
        }
        let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&game_root).expect("open game_root");
        let phys_lsp = vfs
            .read("physics/physics.lsp")
            .expect("physics/physics.lsp in shipped vfs");

        let tmp_root = std::env::temp_dir().join(format!(
            "rbr_test_fifo_subproc_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(tmp_root.join("Physics")).unwrap();
        std::fs::create_dir_all(tmp_root.join("Maps")).unwrap();
        std::fs::write(tmp_root.join("Physics/physics.lsp"), &phys_lsp).unwrap();
        std::fs::copy(
            game_root.join("Maps/track-13_O.col"),
            tmp_root.join("Maps/fifo_stage.col"),
        )
        .unwrap();
        let fifo_mat = tmp_root.join("Maps/fifo_stage.mat");
        let status = std::process::Command::new("mkfifo")
            .arg(&fifo_mat)
            .status()
            .expect("spawn mkfifo");
        assert!(status.success(), "mkfifo failed");

        let exe = std::env::current_exe().expect("current test binary");
        let mut child = std::process::Command::new(exe)
            .args([
                "--exact",
                "tests::fifo_sidecar_nonblocking_subprocess",
                "--nocapture",
            ])
            .env(ENV_ROOT, &tmp_root)
            .spawn()
            .expect("spawn FIFO probe subprocess");

        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(3);
        let child_status = loop {
            match child.try_wait().expect("poll FIFO probe subprocess") {
                Some(st) => break Some(st),
                None if std::time::Instant::now() >= deadline => break None,
                None => std::thread::sleep(std::time::Duration::from_millis(10)),
            }
        };
        let Some(st) = child_status else {
            let _ = child.kill();
            let _ = child.wait();
            let _ = std::fs::remove_dir_all(&tmp_root);
            panic!("FIFO sidecar subprocess hung past 3s deadline and was killed");
        };
        let _ = std::fs::remove_dir_all(&tmp_root);
        assert!(
            st.success(),
            "FIFO sidecar subprocess exited with failure: {st}"
        );
    }

    #[cfg(unix)]
    #[test]
    fn relative_sibling_outside_cwd_under_path_max_subprocess() {
        use std::os::unix::fs::symlink;
        const ENV_FLAG: &str = "RBR_CWD_SIBLING_SUBPROC";
        if std::env::var_os(ENV_FLAG).is_some() {
            let root_rel = std::path::PathBuf::from("../game");
            let shipped = std::path::PathBuf::from("../../../out/rbr_game");
            let car_sgc = "Cars/ProbeCwd/ProbeCwd.sgc";
            let extend_rel = |mut p: std::path::PathBuf, target_len: usize| {
                while p.as_os_str().len() < target_len {
                    let rem = target_len - p.as_os_str().len();
                    let seg = if rem == 102 { 99 } else { (rem - 1).min(100) };
                    p.push("d".repeat(seg));
                }
                p
            };
            let mut menu = super::LauncherMenu::new(
                &root_rel,
                std::path::PathBuf::from("../saves"),
                Some("Maps/track-4_O"),
                Some(car_sgc),
                "dry",
                false,
                true,
            );
            assert!(matches!(
                menu.selected_setup_identity(),
                Some((_, _, rbr_physics::StageSurface::Gravel))
            ));
            let shipped_bareyo = shipped.join("RX_CONTENT/Tracks/Bareyo");
            let make_stage = |dir: &std::path::Path, btb: bool, explicit: bool| {
                if btb {
                    let _ = std::fs::create_dir_all(dir);
                    for f in ["objectlist.ini", "materials.ini"] {
                        std::fs::copy(shipped_bareyo.join(f), dir.join(f)).unwrap();
                    }
                    if explicit {
                        std::fs::write(dir.join("track.ini"), "[INFO]\nphysics=snow\n").unwrap();
                    }
                } else {
                    if let Some(p) = dir.parent() {
                        let _ = std::fs::create_dir_all(p);
                    }
                    std::fs::copy(shipped.join("Maps/track-13_O.col"), dir.with_extension("col"))
                        .unwrap();
                    if explicit {
                        std::fs::copy(
                            shipped.join("Maps/track-13_O.mat"),
                            dir.with_extension("mat"),
                        )
                        .unwrap();
                    }
                }
            };
            for btb in [false, true] {
                if btb && !shipped_bareyo.join("objectlist.ini").is_file() {
                    continue;
                }
                let tag = if btb { "Btb" } else { "Cls" };
                let parent = extend_rel(root_rel.join(format!("Maps/Sib{tag}")), 994);
                let detour = parent.join("D");
                let hop = parent.join("Hop");
                std::fs::create_dir_all(&detour).unwrap();
                let snow = root_rel.join(format!("Snow{tag}"));
                let gravel = root_rel.join(format!("Gravel{tag}"));
                let stage_at = |d: &std::path::Path| {
                    if btb {
                        d.to_path_buf()
                    } else {
                        d.join("Track")
                    }
                };
                for (d, exp) in [(&snow, true), (&gravel, false)] {
                    std::fs::create_dir_all(d.join("Branch")).unwrap();
                    make_stage(&stage_at(d), btb, exp);
                }
                symlink(std::fs::canonicalize(snow.join("Branch")).unwrap(), &hop).unwrap();
                let obs = stage_at(&parent.join("D/../Hop/.."));
                let partial = stage_at(&parent.join("Hop/.."));
                let direct = stage_at(&gravel);
                let to_spec = |p: &std::path::Path| {
                    p.strip_prefix(&root_rel)
                        .unwrap()
                        .to_str()
                        .unwrap()
                        .to_owned()
                };
                let _ = menu.garage_setup_override_for(car_sgc, &to_spec(&obs), "dry");
                std::fs::remove_file(&hop).unwrap();
                symlink(std::fs::canonicalize(gravel.join("Branch")).unwrap(), &hop).unwrap();
                assert!(
                    menu.garage_setup_override_for(car_sgc, &to_spec(&obs), "dry")
                        .is_none(),
                    "btb={btb}: exact ../ sibling route near PATH_MAX must fail closed"
                );
                assert!(
                    menu.garage_setup_override_for(car_sgc, &to_spec(&partial), "dry")
                        .is_none(),
                    "btb={btb}: partial ../ sibling route near PATH_MAX must fail closed"
                );
                assert!(
                    matches!(
                        menu.garage_setup_override_for(car_sgc, &to_spec(&direct), "dry"),
                        Some(super::LaunchSetupOverride::Garage {
                            surface: rbr_physics::StageSurface::Gravel,
                            ..
                        })
                    ),
                    "btb={btb}: unrelated Gravel stage must remain Gravel"
                );

                // Also test nested query detour `Outer/Inner/../../Jump/Inner/../..` outside cwd:
                let nparent = extend_rel(root_rel.join(format!("Maps/Nest{tag}")), 970);
                std::fs::create_dir_all(nparent.join("Outer/Inner")).unwrap();
                let jump = nparent.join("Jump");
                symlink(std::fs::canonicalize(snow.join("Branch")).unwrap(), &jump).unwrap();
                let nobs = stage_at(&nparent.join("Jump/.."));
                let nested = stage_at(&nparent.join("Outer/Inner/../../Jump/Inner/../.."));
                let ndirect = stage_at(&nparent);
                let _ = menu.garage_setup_override_for(car_sgc, &to_spec(&nobs), "dry");
                std::fs::remove_file(&jump).unwrap();
                std::fs::create_dir_all(jump.join("Inner")).unwrap();
                make_stage(&ndirect, btb, false);
                assert!(
                    menu.garage_setup_override_for(car_sgc, &to_spec(&nested), "dry")
                        .is_none(),
                    "btb={btb}: nested ../ sibling query near PATH_MAX must fail closed"
                );
                assert!(
                    matches!(
                        menu.garage_setup_override_for(car_sgc, &to_spec(&ndirect), "dry"),
                        Some(super::LaunchSetupOverride::Garage {
                            surface: rbr_physics::StageSurface::Gravel,
                            ..
                        })
                    ),
                    "btb={btb}: untouched direct stage outside cwd must remain Gravel"
                );
            }
            // Round 32 Finding: case-only rename of a long shared ancestor above `cwd` on
            // case-insensitive volumes must still rebase `../game/...` under `PATH_MAX` when
            // comparing case-folded route variants (`Hop` vs `hOP`) for both classic and BTB.
            if let Ok(cur_launch) = std::env::current_dir()
                && let Some(cur_anc) = cur_launch.parent()
                && let Some(anc_name) = cur_anc.file_name().and_then(|n| n.to_str())
                && anc_name != anc_name.to_ascii_lowercase()
                && cur_anc
                    .with_file_name(anc_name.to_ascii_lowercase())
                    .is_dir()
            {
                let to_spec = |p: &std::path::Path| {
                    p.strip_prefix(&root_rel)
                        .unwrap()
                        .to_str()
                        .unwrap()
                        .to_owned()
                };
                let mut pairs = Vec::new();
                for btb in [false, true] {
                    if btb && !shipped_bareyo.join("objectlist.ini").is_file() {
                        continue;
                    }
                    let tag = if btb { "CaseAncBtb" } else { "CaseAncCls" };
                    let parent = extend_rel(root_rel.join(format!("Maps/Sib{tag}")), 994);
                    let detour = parent.join("D");
                    let hop = parent.join("Hop");
                    std::fs::create_dir_all(&detour).unwrap();
                    let snow = root_rel.join(format!("Snow{tag}"));
                    let gravel = root_rel.join(format!("Gravel{tag}"));
                    let stage_at = |d: &std::path::Path| {
                        if btb {
                            d.to_path_buf()
                        } else {
                            d.join("Track")
                        }
                    };
                    for (d, exp) in [(&snow, true), (&gravel, false)] {
                        std::fs::create_dir_all(d.join("Branch")).unwrap();
                        make_stage(&stage_at(d), btb, exp);
                    }
                    symlink(std::fs::canonicalize(snow.join("Branch")).unwrap(), &hop).unwrap();
                    let obs = stage_at(&parent.join("D/../Hop/.."));
                    let folded = stage_at(&parent.join("hOP/.."));
                    let _ = menu.garage_setup_override_for(car_sgc, &to_spec(&obs), "dry");
                    let gravel_stage = stage_at(&gravel);
                    pairs.push((btb, hop, gravel, gravel_stage, folded));
                }
                let tmp_anc = cur_anc.with_file_name(format!(
                    "__r33_case_anc_tmp_{}__",
                    std::process::id()
                ));
                let low_anc = cur_anc.with_file_name(anc_name.to_ascii_lowercase());
                let _ = std::fs::remove_dir_all(&tmp_anc);
                std::fs::rename(cur_anc, &tmp_anc).unwrap();
                std::fs::rename(&tmp_anc, &low_anc).unwrap();
                // Refresh the Garage pack identity to the post-rename path while retaining the
                // pre-rename recorded stage expectations, so the Gravel control is non-vacuous.
                menu.setup_car_key.clear();
                assert!(menu.reload_setup_for_selected_car());
                for (btb, hop, gravel, gravel_stage, folded) in pairs {
                    std::fs::remove_file(&hop).unwrap();
                    symlink(std::fs::canonicalize(gravel.join("Branch")).unwrap(), &hop).unwrap();
                    assert!(
                        menu.garage_setup_override_for(car_sgc, &to_spec(&folded), "dry")
                            .is_none(),
                        "btb={btb}: case-only rename of shared cwd ancestor must still block case-folded hOP route near PATH_MAX"
                    );
                    assert!(
                        matches!(
                            menu.garage_setup_override_for(
                                car_sgc,
                                &to_spec(&gravel_stage),
                                "dry",
                            ),
                            Some(super::LaunchSetupOverride::Garage {
                                surface: rbr_physics::StageSurface::Gravel,
                                ..
                            })
                        ),
                        "btb={btb}: unrelated Gravel stage after shared ancestor case rename must remain Gravel"
                    );
                }
            }
            let _ = std::fs::remove_dir_all(&root_rel);
            let _ = std::fs::remove_dir_all("../saves");
            return;
        }

        let game_root = std::path::PathBuf::from("../../out/rbr_game");
        let punto = game_root.join("Physics/Abarth Grande Punto S2000");
        if !game_root.join("Maps/track-4_O.col").is_file() || !punto.join("gravel.lsp").is_file() {
            return;
        }
        let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&game_root).expect("open game_root");
        let phys_lsp = vfs.read("physics/physics.lsp").expect("physics.lsp");
        let anc_seg = format!("{}_{}", "CaseAnc".repeat(12), std::process::id());
        let base_rel = std::path::PathBuf::from("../../out").join(&anc_seg);
        let base_rel_low =
            std::path::PathBuf::from("../../out").join(anc_seg.to_ascii_lowercase());
        let _ = std::fs::remove_dir_all(&base_rel);
        let _ = std::fs::remove_dir_all(&base_rel_low);
        let launch_dir = base_rel.join("launch");
        let fix_game = base_rel.join("game");
        std::fs::create_dir_all(&launch_dir).unwrap();
        std::fs::create_dir_all(fix_game.join("Physics/ProbeCwd/setups")).unwrap();
        std::fs::create_dir_all(fix_game.join("Cars/ProbeCwd")).unwrap();
        std::fs::create_dir_all(fix_game.join("Maps")).unwrap();
        std::fs::write(fix_game.join("Physics/physics.lsp"), &phys_lsp).unwrap();
        for f in ["common.lsp", "gravel.lsp", "r_gravel.lsp", "setups/d_gravel.lsp"] {
            std::fs::copy(punto.join(f), fix_game.join("Physics/ProbeCwd").join(f)).unwrap();
        }
        std::fs::write(fix_game.join("Cars/ProbeCwd/ProbeCwd.sgc"), []).unwrap();
        for ext in ["col", "lbs"] {
            let p = format!("Maps/track-4_O.{ext}");
            std::fs::copy(game_root.join(&p), fix_game.join(&p)).unwrap();
        }
        let exe = std::env::current_exe().expect("current test binary");
        let status = std::process::Command::new(exe)
            .current_dir(&launch_dir)
            .args([
                "--exact",
                "tests::relative_sibling_outside_cwd_under_path_max_subprocess",
                "--nocapture",
            ])
            .env(ENV_FLAG, "1")
            .status()
            .expect("spawn cwd-sibling subprocess");
        let _ = std::fs::remove_dir_all(&base_rel);
        let _ = std::fs::remove_dir_all(&base_rel_low);
        assert!(
            status.success(),
            "cwd-sibling near-PATH_MAX subprocess failed: {status}"
        );
    }

    #[test]
    fn replay_wheel_speed_unwraps_tau_and_short_loop_wraps_cleanly() {
        // Sol R1 #5 counterexample: `6.2 -> 0.21681452` rad @ 30 Hz = `+0.30 rad` -> `10.206 km/h` (NOT 203.55!).
        let speeds = super::compute_replay_wheel_speeds_kmh(
            [6.2; 4],
            [0.216_814_52; 4],
            1.0 / 30.0,
            10.2,
            2,
            false,
            None,
            [false; 4],
        );
        for (i, &kmh) in speeds.iter().enumerate() {
            assert!(
                (kmh - 10.206).abs() < 0.05,
                "wheel {i} wrapped spin must compute ~10.206 km/h, got {kmh:.3}"
            );
        }

        // Sol R3 #2 counterexample: Neutral rollback `1.0 -> 0.7` rad @ 30 Hz (`10.206 km/h`, gear=1)
        // MUST stay `-0.30 rad` -> `10.206 km/h` (NOT forward-wrapped `+5.983 rad` = `203.548 km/h`!).
        let speeds_rollback = super::compute_replay_wheel_speeds_kmh(
            [1.0; 4],
            [0.7; 4],
            1.0 / 30.0,
            10.206,
            1,
            false,
            None,
            [false; 4],
        );
        for (i, &kmh) in speeds_rollback.iter().enumerate() {
            assert!(
                (kmh - 10.206).abs() < 0.05,
                "wheel {i} neutral rollback must compute ~10.206 km/h (not 203.548!), got {kmh:.3}"
            );
        }

        // Sol R2 #3 counterexample: `0.250000 -> 4.953116` rad @ 30 Hz (160 km/h forward!) must
        // unwrap to `+4.703116 rad` -> `160.0 km/h` (NOT shortest-arc backward `53.75 km/h`!).
        let speeds_160 = super::compute_replay_wheel_speeds_kmh(
            [0.25; 4],
            [4.953_116; 4],
            1.0 / 30.0,
            160.0,
            5,
            false,
            Some(1.48),
            [false; 4],
        );
        for (i, &kmh) in speeds_160.iter().enumerate() {
            assert!(
                (kmh - 160.0).abs() < 0.1,
                "wheel {i} 160 km/h forward spin must unwrap to ~160.0 km/h (not 53.75!), got {kmh:.3}"
            );
        }

        // Sol R4 #2: Sideways slide @ 120 km/h with 0.0945 m longitudinal travel (`1.0 -> 1.3`) ->
        // `10.206 km/h` (NOT `223.96 km/h`!), and exact 1-turn roll (`0.25 -> 0.25`) -> `213.754 km/h`!
        let speeds_slide = super::compute_replay_wheel_speeds_kmh(
            [1.0; 4],
            [1.3; 4],
            1.0 / 30.0,
            120.0,
            4,
            false,
            Some(0.0945),
            [false; 4],
        );
        assert!(
            (speeds_slide[0] - 10.206).abs() < 0.05,
            "sideways slide must use longitudinal displacement (~10.206 km/h), got {:.3}",
            speeds_slide[0]
        );
        let speeds_one_turn = super::compute_replay_wheel_speeds_kmh(
            [0.25; 4],
            [0.25; 4],
            1.0 / 30.0,
            213.753_97,
            5,
            false,
            Some(std::f32::consts::TAU * 0.315),
            [false; 4],
        );
        assert!(
            (speeds_one_turn[0] - 213.754).abs() < 0.1,
            "exact 1-turn roll must report ~213.754 km/h (not 0.0!), got {:.3}",
            speeds_one_turn[0]
        );

        // Sol R5 #1: Handbrake at 120 km/h with locked rear wheels (`0.25 -> 0.25`, `wheel_braked[2..4]=true`)
        // keeps rear wheels at `0.0 km/h` while front wheels roll at `120.0 km/h`!
        let front_d = (120.0 / 3.6 / 0.315) / 30.0;
        let speeds_hb = super::compute_replay_wheel_speeds_kmh(
            [0.25, 0.25, 0.25, 0.25],
            [0.25 + front_d, 0.25 + front_d, 0.25, 0.25],
            1.0 / 30.0,
            120.0,
            4,
            false,
            Some(120.0 / 3.6 / 30.0),
            [false, false, true, true],
        );
        assert!(
            (speeds_hb[0] - 120.0).abs() < 0.2 && speeds_hb[2] == 0.0 && speeds_hb[3] == 0.0,
            "handbrake-locked rear wheels must report 0 km/h while fronts roll at 120 km/h: {speeds_hb:?}"
        );

        // Sol R5 #2: Skipping a frame (15 Hz update on 30 Hz 75 km/h recording with fixed `0.25` phase)
        // measures `ReplayPlayer`'s canonical `unwrapped_wheel_spin` -> `0.0 km/h` (NOT `106.877 km/h`!).
        let f_sk0 = rbr_formats::replay::ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0; 3],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            speed_kmh: 75.0,
            engine_rpm: 3000.0,
            gear_idx: 3,
            surface_id: 0,
            flags: 0,
            throttle: 0.0,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [0.25; 4],
            wheel_jounce: [0.0; 4],
        };
        let step_75 = 75.0 / 3.6 / 30.0;
        let sk_rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "test".to_string(),
                car_path: "test".to_string(),
                physics_pack: "test".to_string(),
                stage_time_s: 2.0 / 30.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![
                f_sk0,
                rbr_formats::replay::ReplayFrame {
                    time_s: 1.0 / 30.0,
                    car_origin_phys: [0.0, -step_75, 0.0],
                    ..f_sk0
                },
                rbr_formats::replay::ReplayFrame {
                    time_s: 2.0 / 30.0,
                    car_origin_phys: [0.0, -2.0 * step_75, 0.0],
                    ..f_sk0
                },
            ],
        };
        let mut sk_player = rbr_gameplay::ReplayPlayer::new(sk_rec, false);
        let p_start = sk_player.sample_at(0.0).expect("t=0");
        let p_skip = sk_player.advance(2.0 / 30.0).expect("15 Hz skip step");
        let skip_speeds = super::compute_replay_wheel_speeds_kmh(
            p_start.cumulative_wheel_travel_rad,
            p_skip.cumulative_wheel_travel_rad,
            2.0 / 30.0,
            p_skip.frame.speed_kmh,
            p_skip.frame.gear_idx,
            true,
            None,
            [false; 4],
        );
        assert_eq!(
            skip_speeds, [0.0; 4],
            "15 Hz skipped-frame playback must match cumulative 30 Hz trajectory (0 km/h, not 106.9!)"
        );

        // Sol R6 #1: NaN on frame 0 (`[NaN, 0.25, 1.25]`) must recover cleanly to `34.02 km/h`
        // on interval `1 -> 2` for both legacy and unwrapped-flagged replays!
        for flags in [0u8, rbr_formats::replay::REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN] {
            let fn_rec = rbr_formats::replay::ReplayRecording {
                header: rbr_formats::replay::ReplayHeader {
                    stage_spec: "test".to_string(),
                    car_path: "test".to_string(),
                    physics_pack: "test".to_string(),
                    stage_time_s: 2.0 / 30.0,
                    penalties_s: 0.0,
                    sample_hz: 30.0,
                },
                frames: vec![
                    rbr_formats::replay::ReplayFrame {
                        time_s: 0.0,
                        speed_kmh: 34.02,
                        flags,
                        wheel_spin: [f32::NAN, 0.25, 0.0, 0.0],
                        ..f_sk0
                    },
                    rbr_formats::replay::ReplayFrame {
                        time_s: 1.0 / 30.0,
                        speed_kmh: 34.02,
                        flags,
                        wheel_spin: [0.25, 1.25, 0.0, 0.0],
                        ..f_sk0
                    },
                    rbr_formats::replay::ReplayFrame {
                        time_s: 2.0 / 30.0,
                        speed_kmh: 34.02,
                        flags,
                        wheel_spin: [1.25, 2.25, 0.0, 0.0],
                        ..f_sk0
                    },
                ],
            };
            let fn_player = rbr_gameplay::ReplayPlayer::new(fn_rec, false);
            let pa = fn_player.sample_at(1.25 / 30.0).expect("t=1.25/30");
            let pb = fn_player.sample_at(1.75 / 30.0).expect("t=1.75/30");
            let fn_speeds = super::compute_replay_wheel_speeds_kmh(
                pa.cumulative_wheel_travel_rad,
                pb.cumulative_wheel_travel_rad,
                0.5 / 30.0,
                pb.frame.speed_kmh,
                pb.frame.gear_idx,
                true,
                None,
                [false; 4],
            );
            assert!(
                (fn_speeds[0] - 34.02).abs() < 0.05,
                "flags={flags}: wheel 0 with NaN frame 0 must recover to 34.02 km/h on interval 1->2, got {:?}",
                fn_speeds
            );
        }

        // Sol R6 #2: Braked `+0.0002 rad` creep at 120 km/h @ 30 Hz produces the exact same
        // `0.006804 km/h` both away from and across the `0 / TAU` wrap seam!
        let speeds_creep_int = super::compute_replay_wheel_speeds_kmh(
            [0.25; 4],
            [0.2502; 4],
            1.0 / 30.0,
            120.0,
            4,
            false,
            Some(120.0 / 3.6 / 30.0),
            [true; 4],
        );
        let speeds_creep_seam = super::compute_replay_wheel_speeds_kmh(
            [std::f32::consts::TAU - 0.0001; 4],
            [0.0001; 4],
            1.0 / 30.0,
            120.0,
            4,
            false,
            Some(120.0 / 3.6 / 30.0),
            [true; 4],
        );
        assert!(
            (speeds_creep_int[0] - 0.006_804).abs() < 1e-3
                && (speeds_creep_seam[0] - 0.006_804).abs() < 1e-3,
            "braked +0.0002 rad creep must be phase-invariant across 0/TAU seam: int={:.6} seam={:.6}",
            speeds_creep_int[0],
            speeds_creep_seam[0]
        );

        // Sol R6 #3: Reversal `0.25 -> 1.25 -> 0.25` preserves `34.02 km/h` tread travel at BOTH
        // 30 Hz and 15 Hz (skipping the peak frame 1)!
        let rev_rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "test".to_string(),
                car_path: "test".to_string(),
                physics_pack: "test".to_string(),
                stage_time_s: 2.0 / 30.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![
                rbr_formats::replay::ReplayFrame {
                    time_s: 0.0,
                    flags: rbr_formats::replay::REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN,
                    wheel_spin: [0.25; 4],
                    ..f_sk0
                },
                rbr_formats::replay::ReplayFrame {
                    time_s: 1.0 / 30.0,
                    flags: rbr_formats::replay::REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN,
                    wheel_spin: [1.25; 4],
                    ..f_sk0
                },
                rbr_formats::replay::ReplayFrame {
                    time_s: 2.0 / 30.0,
                    flags: rbr_formats::replay::REPLAY_FLAG_UNWRAPPED_WHEEL_SPIN,
                    wheel_spin: [0.25; 4],
                    ..f_sk0
                },
            ],
        };
        let rev_player = rbr_gameplay::ReplayPlayer::new(rev_rec, false);
        let rp0 = rev_player.sample_at(0.0).expect("t=0");
        let rp1 = rev_player.sample_at(1.0 / 30.0).expect("t=1/30");
        let rp2 = rev_player.sample_at(2.0 / 30.0).expect("t=2/30");
        let rev_30a = super::compute_replay_wheel_speeds_kmh(
            rp0.cumulative_wheel_travel_rad,
            rp1.cumulative_wheel_travel_rad,
            1.0 / 30.0,
            rp1.frame.speed_kmh,
            rp1.frame.gear_idx,
            true,
            None,
            [false; 4],
        );
        let rev_30b = super::compute_replay_wheel_speeds_kmh(
            rp1.cumulative_wheel_travel_rad,
            rp2.cumulative_wheel_travel_rad,
            1.0 / 30.0,
            rp2.frame.speed_kmh,
            rp2.frame.gear_idx,
            true,
            None,
            [false; 4],
        );
        let rev_15 = super::compute_replay_wheel_speeds_kmh(
            rp0.cumulative_wheel_travel_rad,
            rp2.cumulative_wheel_travel_rad,
            2.0 / 30.0,
            rp2.frame.speed_kmh,
            rp2.frame.gear_idx,
            true,
            None,
            [false; 4],
        );
        assert!(
            (rev_30a[0] - 34.02).abs() < 0.05
                && (rev_30b[0] - 34.02).abs() < 0.05
                && (rev_15[0] - 34.02).abs() < 0.05,
            "reversal 0.25->1.25->0.25 must report ~34.02 km/h at both 30 Hz and 15 Hz: 30a={:.3} 30b={:.3} 15={:.3}",
            rev_30a[0],
            rev_30b[0],
            rev_15[0]
        );

        // Unwrapped recording mode (`unwrapped_spin = true`) computes exact speed across multiple turns!
        let speeds_unwrapped = super::compute_replay_wheel_speeds_kmh(
            [12.0; 4],
            [16.703_116; 4],
            1.0 / 30.0,
            160.0,
            5,
            true,
            None,
            [false; 4],
        );
        assert!((speeds_unwrapped[0] - 160.0).abs() < 0.1);

        // 33 ms 2-frame loop with differing endpoint gears sets `pose.wrapped == true` on wrap!
        let f0 = rbr_formats::replay::ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0; 3],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            speed_kmh: 40.0,
            engine_rpm: 3000.0,
            gear_idx: 2,
            surface_id: 0,
            flags: 0,
            throttle: 0.5,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [0.0; 4],
            wheel_jounce: [0.0; 4],
        };
        let f1 = rbr_formats::replay::ReplayFrame {
            time_s: 0.033,
            gear_idx: 4,
            ..f0
        };
        let rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "test".to_string(),
                car_path: "test".to_string(),
                physics_pack: "test".to_string(),
                stage_time_s: 0.033,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![f0, f1],
        };
        let mut player = rbr_gameplay::ReplayPlayer::new(rec, true);
        let p0 = player.advance(0.020).expect("step 0");
        assert!(!p0.wrapped);
        let p1 = player.advance(0.020).expect("wrap step on 33 ms loop");
        assert!(
            p1.wrapped,
            "33 ms replay loop must flag pose.wrapped=true so viewer resets instead of triggering shift"
        );
    }

    #[test]
    fn replay_car_cli_override_clears_placeholder_slot() {
        // Sol R1 #5 counterexample: `--car Cars/XSARA/XSARA.sgc` on a `slot-6` placeholder must
        // clear slot 6 and resolve XSARA's own slot & audio car name.
        let root = std::path::PathBuf::from("../../out/rbr_game");
        let (car_path, slot, audio_name) = super::resolve_replay_audio_identity(
            &root,
            Some("Cars/XSARA/XSARA.sgc"),
            "car-slot-6",
            "slot-6",
        );
        assert_eq!(car_path, "Cars/XSARA/XSARA.sgc");
        assert_ne!(
            slot,
            Some(6),
            "CLI --car override must clear stale replay slot-6 placeholder"
        );
        assert_eq!(audio_name, "XSARA");
    }

    #[test]
    fn section4_g1_5_viewer_one_shot_attempt_token_blocks_stale_finish_reentry() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s4_attempt_token_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        let mut menu = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            None,
            None,
            "dry",
            false,
            true,
        );
        menu.active_tab = super::MenuTab::Rally;

        let mut stage_results_dismissed = true;
        // 1. Launch SS1 via Enter -> staged only until build_scene_and_rig succeeds.
        let cmd1 = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(cmd1, super::MenuCommand::LaunchDrive { .. }));
        assert!(
            menu.active_run_attempt_token().is_none(),
            "staging a launch must not allocate/mutate attempt token before build succeeds"
        );
        let (_, mut rig_token) = super::apply_launch_drive_outcome::<(), &str>(
            &mut menu,
            &mut stage_results_dismissed,
            Ok(()),
        )
        .expect("successful launch must commit");
        assert!(!stage_results_dismissed);
        assert!(rig_token.is_some());
        assert_eq!(menu.active_run_attempt_token(), rig_token);
        let ss1_spec = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .current_stage()
            .unwrap()
            .stage_spec
            .clone();

        // 1a. Finding 3 regression: while SS1 is still unconsumed, attempting a relaunch that fails
        // to load via the viewer's `apply_launch_drive_outcome` Err branch (same mode OR cross-mode
        // SingleStage) must preserve both `active_run_mode` and the live rig's unconsumed
        // `active_run_attempt_token` so Esc-resuming and finishing SS1 still credits SS1!
        let cmd_fail_same = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(cmd_fail_same, super::MenuCommand::LaunchDrive { .. }));
        assert!(
            super::apply_launch_drive_outcome::<(), &str>(
                &mut menu,
                &mut stage_results_dismissed,
                Err("missing stage lbs"),
            )
            .is_none()
        );
        assert!(menu.open);
        assert_eq!(menu.active_run_mode, super::ActiveRunMode::RallyCampaign);
        assert_eq!(
            menu.active_run_attempt_token(),
            rig_token,
            "failed Rally relaunch must not invalidate the retained rig's attempt token"
        );

        menu.active_tab = super::MenuTab::SingleStage;
        let cmd_fail_cross = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(cmd_fail_cross, super::MenuCommand::LaunchDrive { .. }));
        assert!(
            super::apply_launch_drive_outcome::<(), &str>(
                &mut menu,
                &mut stage_results_dismissed,
                Err("missing car sgc"),
            )
            .is_none()
        );
        assert_eq!(
            menu.active_run_mode,
            super::ActiveRunMode::RallyCampaign,
            "failed cross-mode SingleStage launch must not clobber retained RallyCampaign mode"
        );
        assert_eq!(
            menu.active_run_attempt_token(),
            rig_token,
            "failed cross-mode SingleStage launch must not clear retained RallyCampaign attempt token"
        );
        menu.active_tab = super::MenuTab::Rally;

        // Finish SS1 once -> consumes token and advances campaign to SS2 (idx = 1).
        let _ = menu.submit_finish(
            &ss1_spec,
            120.0,
            0.0,
            None,
            None,
            "TestCar",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            rig_token.take(),
        );
        assert_eq!(menu.active_campaign.as_ref().unwrap().current_stage_idx, 1);
        let p_time_after_ss1 = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .standings
            .iter()
            .find(|s| s.is_player)
            .unwrap()
            .total_time_s;

        // Pressing `R` on results screen restarts the OLD SS1 rig (`rig_token` is now `None`):
        // a second finish MUST NOT be credited to SS2!
        let (_, banner_dup) = menu.submit_finish(
            &ss1_spec,
            115.0,
            0.0,
            None,
            None,
            "TestCar",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            rig_token.take(),
        );
        assert!(banner_dup.as_deref().is_some_and(|b| b.contains("ALREADY RECORDED")));
        assert_eq!(
            menu.active_campaign.as_ref().unwrap().current_stage_idx,
            1,
            "re-finishing old SS1 rig must not advance past SS2"
        );
        assert!(
            (menu
                .active_campaign
                .as_ref()
                .unwrap()
                .standings
                .iter()
                .find(|s| s.is_player)
                .unwrap()
                .total_time_s
                - p_time_after_ss1)
                .abs()
                < 1e-4,
            "re-finishing old SS1 rig must not add time to SS2"
        );

        // 2. Launch SS2 -> finish opens Service Park -> duplicate finish must not double-bill or overwrite!
        let cmd2 = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(cmd2, super::MenuCommand::LaunchDrive { .. }));
        let mut ss2_tok = menu.commit_launched_drive();
        let ss2_spec = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .current_stage()
            .unwrap()
            .stage_spec
            .clone();
        let _ = menu.submit_finish(
            &ss2_spec,
            130.0,
            0.0,
            None,
            None,
            "TestCar",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            ss2_tok.take(),
        );
        assert!(menu.active_campaign.as_ref().unwrap().active_service_park.is_some());
        let p_time_after_ss2 = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .standings
            .iter()
            .find(|s| s.is_player)
            .unwrap()
            .total_time_s;
        let _ = menu.submit_finish(
            &ss2_spec,
            130.0,
            0.0,
            None,
            None,
            "TestCar",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            ss2_tok.take(),
        );
        assert!(
            (menu
                .active_campaign
                .as_ref()
                .unwrap()
                .standings
                .iter()
                .find(|s| s.is_player)
                .unwrap()
                .total_time_s
                - p_time_after_ss2)
                .abs()
                < 1e-4
        );

        // 2b. Jump to final stage, launch, finish once -> re-finishing must not double championship points!
        let last_idx = menu.active_campaign.as_ref().unwrap().itinerary.len() - 1;
        {
            let camp = menu.active_campaign.as_mut().unwrap();
            let _ = camp.commit_service_park();
            camp.current_stage_idx = last_idx;
        }
        let cmd_last = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(cmd_last, super::MenuCommand::LaunchDrive { .. }));
        let mut last_tok = menu.commit_launched_drive();
        let last_spec = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .current_stage()
            .unwrap()
            .stage_spec
            .clone();
        let _ = menu.submit_finish(
            &last_spec,
            50.0,
            0.0,
            None,
            None,
            "TestCar",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            last_tok.take(),
        );
        assert!(menu.active_campaign.as_ref().unwrap().rally_finished);
        let pts_once = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .standings
            .iter()
            .find(|s| s.is_player)
            .unwrap()
            .championship_points;
        assert!(pts_once > 0);
        let _ = menu.submit_finish(
            &last_spec,
            50.0,
            0.0,
            None,
            None,
            "TestCar",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            last_tok.take(),
        );
        let pts_twice = menu
            .active_campaign
            .as_ref()
            .unwrap()
            .standings
            .iter()
            .find(|s| s.is_player)
            .unwrap()
            .championship_points;
        assert_eq!(pts_once, pts_twice, "re-finishing final stage must not double championship points");

        // 3. Hotseat Driver 1 launches -> failed relaunch via viewer `apply_launch_drive_outcome`
        // preserves Driver 1 token -> first finish succeeds and advances to Driver 2 -> stale
        // re-finish MUST NOT score Driver 2!
        menu.active_campaign = None;
        let _ = menu.handle_key(winit::keyboard::KeyCode::KeyH, false);
        assert!(menu.active_hotseat.is_some());
        let hs_cmd = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(hs_cmd, super::MenuCommand::LaunchDrive { .. }));
        let (_, mut d1_tok) = super::apply_launch_drive_outcome::<(), &str>(
            &mut menu,
            &mut stage_results_dismissed,
            Ok(()),
        )
        .expect("hotseat launch commit");
        let hs_fail_cmd = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(hs_fail_cmd, super::MenuCommand::LaunchDrive { .. }));
        assert!(
            super::apply_launch_drive_outcome::<(), &str>(
                &mut menu,
                &mut stage_results_dismissed,
                Err("hotseat reload failed"),
            )
            .is_none()
        );
        assert_eq!(menu.active_run_mode, super::ActiveRunMode::Hotseat);
        assert_eq!(menu.active_run_attempt_token(), d1_tok);

        let hs_spec = menu.active_hotseat.as_ref().unwrap().stage_spec.clone();
        let _ = menu.submit_finish(
            &hs_spec,
            95.0,
            0.0,
            None,
            None,
            "TestCar",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            d1_tok.take(),
        );
        assert_eq!(menu.active_hotseat.as_ref().unwrap().active_driver_idx, 1);
        assert!(!menu.active_hotseat.as_ref().unwrap().round_complete);
        // Stale re-finish from Driver 1's restarted rig before Driver 2 launches:
        let _ = menu.submit_finish(
            &hs_spec,
            92.0,
            0.0,
            None,
            None,
            "TestCar",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            d1_tok.take(),
        );
        let hs = menu.active_hotseat.as_ref().unwrap();
        assert!(!hs.round_complete, "stale Driver 1 re-finish must not complete Hotseat round");
        assert!(
            hs.drivers[1].last_stage_time_s.is_none(),
            "stale Driver 1 re-finish must not score Driver 2 before Driver 2 launches"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    fn make_headless_viewer_app(
        root: &std::path::Path,
        saves_dir: std::path::PathBuf,
        cli: super::CliArgs,
        rig: Option<super::DrivingRig>,
        replay_rig: Option<super::ReplayRig>,
    ) -> super::ViewerApp {
        let mut menu = super::LauncherMenu::new(root, saves_dir, None, None, "dry", false, true);
        menu.open = false;
        let initial_hud_config = menu.hud_config;
        let now = std::time::Instant::now();
        super::ViewerApp {
            cli,
            scene: super::empty_scene_for_root(root),
            rig,
            replay_rig,
            menu_audio: None,
            menu,
            prev_applied_hud_config: initial_hud_config,
            input_mgr: crate::input::InputManager::new(false),
            camera: rbr_render::Camera::look_at(
                glam::Vec3::new(0.0, 2.0, -5.0),
                glam::Vec3::ZERO,
                60.0,
            ),
            width: 1280,
            height: 720,
            surface_lifecycle: super::SurfaceLifecycle::new(1280, 720),
            window: None,
            surface: None,
            surface_config: None,
            renderer: None,
            keys_down: std::collections::HashSet::new(),
            mouse_dragging: false,
            last_cursor: None,
            turntable_dragging: false,
            turntable_last_cursor: None,
            turntable_orbit: super::TurntableOrbitState::default(),
            turntable_loader: super::CarTurntableLoader::default(),
            mouse_pos: (0.0, 0.0),
            menu_wheel_accum: 0.0,
            window_focused: true,
            pause_menu_open: false,
            pause_menu_selected: 0,
            pause_menu_hovered: None,
            pacenote_editor: None,
            stage_results_dismissed: false,
            school_tracker: None,
            prev_cam_eye: None,
            asset_cache: std::sync::Arc::new(rbr_render::AssetCache::new(
                rbr_render::DEFAULT_MAX_CACHE_BYTES,
            )),
            vfs_cache: super::WarmVfsCache::default(),
            async_loading: false,
            active_load: None,
            last_frame: now,
            last_title_update: now,
            last_window_title: String::new(),
        }
    }

    #[test]
    fn section4_g1_6_viewer_school_submit_finish_uses_retail_judged_medal() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s4_school_grade_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        // 1. Verify retail `RBR!0x005657f0` launcher stage mapping (`B1->81`, `B3->83`, `A5->85`,
        //    `A6->86`, `A8->73`) directly through `LauncherMenu::handle_key(Enter)`.
        let mut probe_menu =
            super::LauncherMenu::new(&root, tmp_saves.clone(), None, None, "dry", false, true);
        probe_menu.active_tab = super::MenuTab::School;
        for (code, expected_spec) in [
            ("B1", "Maps/track-81_M"),
            ("B3", "Maps/track-83_M"),
            ("A5", "Maps/track-85_M"),
            ("A6", "Maps/track-86_M"),
            ("A8", "Maps/track-73_M"),
        ] {
            let idx = probe_menu
                .school
                .lessons
                .iter()
                .position(|l| l.code == code)
                .unwrap();
            probe_menu.selected_lesson = idx;
            let cmd = probe_menu.handle_key(winit::keyboard::KeyCode::Enter, false);
            let super::MenuCommand::LaunchDrive { stage_spec, .. } = cmd else {
                panic!("expected LaunchDrive for school lesson {code}");
            };
            assert_eq!(
                stage_spec, expected_spec,
                "school lesson {code} must launch retail stage {expected_spec}"
            );
            probe_menu.cancel_pending_launch();
        }

        // Helper: load a real headless `ViewerApp` for a shipped Rally School stage & lesson.
        let build_school_app = |stage_spec: &str, lesson_code: &str| {
            let mut cli = test_cli_args(root.clone());
            cli.stage = Some(stage_spec.to_string());
            cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
            cli.drive = true;
            cli.no_countdown = true;
            cli.no_audio = true;
            cli.no_hud = true;
            let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build school rig");
            let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);
            let lidx = app
                .menu
                .school
                .lessons
                .iter()
                .position(|l| l.code == lesson_code)
                .unwrap();
            app.menu.prepare_launch_mode(super::ActiveRunMode::RallySchool { lesson_idx: lidx });
            let _ = app.menu.commit_launched_drive();
            app.reset_school_tracker_if_active();
            assert!(app.school_tracker.is_some());
            (app, lidx)
        };

        // 2. Production `ViewerApp::update_frame` on A5 (`track-85_M`, untimed tarmac yard stop):
        //    retail `RBR!0x00499033..0x004990c9` requires L-infinity offset strictly `< 2.0 m`!
        let (mut app_a5, a5_idx) = build_school_app("Maps/track-85_M", "A5");
        let a5_dl = app_a5.rig.as_ref().unwrap().session.driveline.clone();
        let (p_a5_gate, tan_a5_gate) = a5_dl.sample_at_distance(27.539).unwrap();
        let left_a5 = glam::Vec3::Z.cross(tan_a5_gate).normalize_or(glam::Vec3::X);
        // Move car smoothly to 27.539 m, then hold Brake with `4.0 m` lateral offset AND an exact
        // `2.05 m` world-axis L-infinity offset: production `ViewerApp::update_frame` MUST NOT finish!
        let linf_unit = left_a5.x.abs().max(left_a5.y.abs()).max(1e-3);
        app_a5.keys_down.insert(winit::keyboard::KeyCode::KeyS);
        for lat_m in [4.0_f32, 2.05 / linf_unit] {
            let rig = app_a5.rig.as_mut().unwrap();
            let pos = p_a5_gate + left_a5 * lat_m;
            rig.sim
                .reset_to_pose(&rig.stage_collision, pos, tan_a5_gate, false);
            rig.session.projection = a5_dl.project_near_distance(pos, 27.539, 15.0);
            app_a5.update_frame(1.0 / 60.0);
            assert!(
                matches!(app_a5.rig.as_ref().unwrap().session.phase, rbr_gameplay::StagePhase::Running),
                "A5 yard stop at {lat_m} m lateral offset must NOT finish in ViewerApp::update_frame"
            );
            assert_eq!(app_a5.menu.school.lessons[a5_idx].medal, rbr_gameplay::SchoolMedal::None);
        }
        // Now stop inside `< 2.0 m` L-infinity box (`0.5 m` lateral offset):
        // production `ViewerApp::update_frame` MUST immediately finish and award Gold!
        {
            let rig = app_a5.rig.as_mut().unwrap();
            let pos = p_a5_gate + left_a5 * 0.5;
            rig.sim
                .reset_to_pose(&rig.stage_collision, pos, tan_a5_gate, false);
            rig.session.projection = a5_dl.project_near_distance(pos, 27.539, 15.0);
        }
        app_a5.update_frame(1.0 / 60.0);
        assert!(
            matches!(app_a5.rig.as_ref().unwrap().session.phase, rbr_gameplay::StagePhase::Finished(_)),
            "A5 valid yard stop (< 2.0 m L-inf) must immediately finish in ViewerApp::update_frame"
        );
        assert_eq!(app_a5.menu.school.lessons[a5_idx].medal, rbr_gameplay::SchoolMedal::Gold);

        // 3. Production `ViewerApp::update_frame` on B3 (`track-83_M`):
        //    drive through speed window `[113.31..115.91]` and stop at `162.0 m` (`9.5 s`):
        //    (a) 82 km/h (< 87 km/h) -> `update_frame` finishes, runs judge, fails (None medal)!
        //    (b) 100 km/h + 9.5 s -> `update_frame` finishes, awards Silver, saves & reloads Silver!
        let run_b3_in_viewer = |zone_speed_kmh: f32| {
            let (mut app, b3_idx) = build_school_app("Maps/track-83_M", "B3");
            let dl = app.rig.as_ref().unwrap().session.driveline.clone();
            let (p_zone, tan_zone) = dl.sample_at_distance(114.5).unwrap();
            let (p_stop, tan_stop) = dl.sample_at_distance(162.0).unwrap();

            // Place car at speed zone [113.31..115.91] moving at `zone_speed_kmh` and step
            // production `app.update_frame` so `school_tracker` observes the live speed window!
            {
                let rig = app.rig.as_mut().unwrap();
                rig.sim
                    .reset_to_pose(&rig.stage_collision, p_zone, tan_zone, false);
                let vel = tan_zone * (zone_speed_kmh / 3.6);
                rig.sim.state.linear_vel_phys = vel;
                rig.sim.state.speed_kmh = zone_speed_kmh;
                rig.sim.state.forward_speed_mps = zone_speed_kmh / 3.6;
                rig.session.projection = dl.project_near_distance(p_zone, 114.5, 15.0);
                rig.session.race_time_s = 5.0;
            }
            app.keys_down.insert(winit::keyboard::KeyCode::KeyW);
            app.update_frame(1.0 / 60.0);
            app.keys_down.clear();
            assert!(matches!(
                app.rig.as_ref().unwrap().session.phase,
                rbr_gameplay::StagePhase::Running
            ));

            // Place car stationary at stop box `162.0 m` at `t = 9.4833 s` and step production
            // `app.update_frame(1/60)` -> lands at `9.500 s` (Silver window `9.0 < t <= 10.0`)!
            {
                let rig = app.rig.as_mut().unwrap();
                rig.sim
                    .reset_to_pose(&rig.stage_collision, p_stop, tan_stop, false);
                rig.session.projection = dl.project_near_distance(p_stop, 162.0, 15.0);
                rig.session.race_time_s = 9.5 - (1.0 / 60.0);
            }
            app.keys_down.insert(winit::keyboard::KeyCode::KeyS);
            app.update_frame(1.0 / 60.0);
            (app, b3_idx)
        };

        let (app_slow, b3_idx) = run_b3_in_viewer(82.0);
        assert!(
            matches!(app_slow.rig.as_ref().unwrap().session.phase, rbr_gameplay::StagePhase::Finished(_)),
            "B3 stop at 162 m must finish immediately inside ViewerApp::update_frame"
        );
        assert_eq!(
            app_slow.menu.school.lessons[b3_idx].medal,
            rbr_gameplay::SchoolMedal::None,
            "82 km/h B3 run in ViewerApp::update_frame must fail judge and award no medal"
        );
        assert!(
            app_slow
                .rig
                .as_ref()
                .unwrap()
                .session
                .banner
                .as_ref()
                .is_some_and(|b| b.subtitle.contains("FAILED")),
            "82 km/h B3 run in ViewerApp::update_frame must show FAILED banner"
        );

        let (app_silver, b3_idx) = run_b3_in_viewer(100.0);
        let rbr_gameplay::StagePhase::Finished(res_silver) =
            &app_silver.rig.as_ref().unwrap().session.phase
        else {
            panic!("B3 100 km/h stop at 162 m must finish immediately in ViewerApp::update_frame");
        };
        assert!((res_silver.total_time_s - 9.5).abs() < 0.05);
        assert_eq!(
            app_silver.menu.school.lessons[b3_idx].medal,
            rbr_gameplay::SchoolMedal::Silver,
            "9.5 s B3 stop in ViewerApp::update_frame must award Silver (not Gold!)"
        );

        // Reload fresh menu from `tmp_saves/school.ini`: Silver must remain Silver!
        let reloaded_menu =
            super::LauncherMenu::new(&root, tmp_saves.clone(), None, None, "dry", false, true);
        assert_eq!(
            reloaded_menu.school.lessons[b3_idx].medal,
            rbr_gameplay::SchoolMedal::Silver,
            "reloaded viewer school profile must preserve Silver medal instead of promoting to Gold"
        );

        // 4. Production `ViewerApp::update_frame` on A9 (`track-88_M`, time-only `.dls` `[35, 40, 50]`
        //    with zero authored gates or speed zones): a clean 30.0 s finish with peak speed
        //    ~62.3 km/h (< 75 km/h) MUST earn Gold, NEVER `FAILED: BELOW TARGET SPEED`!
        let (mut app_a9, a9_idx) = build_school_app("Maps/track-88_M", "A9");
        let a9_dl = app_a9.rig.as_ref().unwrap().session.driveline.clone();
        let a9_finish_m = app_a9.rig.as_ref().unwrap().session.markers.finish_m;
        let (p_pre_fin, tan_pre_fin) = a9_dl.sample_at_distance(a9_finish_m - 0.1).unwrap();
        {
            let rig = app_a9.rig.as_mut().unwrap();
            rig.sim
                .reset_to_pose(&rig.stage_collision, p_pre_fin, tan_pre_fin, false);
            let vel = tan_pre_fin * (62.3 / 3.6);
            rig.sim.state.linear_vel_phys = vel;
            rig.sim.state.speed_kmh = 62.3;
            rig.sim.state.forward_speed_mps = 62.3 / 3.6;
            rig.session.projection = a9_dl.project_near_distance(p_pre_fin, a9_finish_m - 0.1, 15.0);
            rig.session.race_time_s = 30.0 - (1.0 / 60.0);
        }
        app_a9.keys_down.insert(winit::keyboard::KeyCode::KeyW);
        app_a9.update_frame(1.0 / 60.0);
        assert!(
            matches!(app_a9.rig.as_ref().unwrap().session.phase, rbr_gameplay::StagePhase::Finished(_)),
            "A9 crossing finish line in ViewerApp::update_frame must transition to Finished"
        );
        assert_eq!(
            app_a9.menu.school.lessons[a9_idx].medal,
            rbr_gameplay::SchoolMedal::Gold,
            "A9 30.0 s run at 62.3 km/h peak in ViewerApp::update_frame must award Gold (no synthetic 75 km/h floor)"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn section4_g1_1_viewer_replay_tv_projection_reanchors_on_track10_respawn() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s4_replay_tv_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let make_replay_app = |stage_name: &str,
                               dl: rbr_gameplay::DrivelineTrack,
                               dls: &rbr_formats::dls::DlsFile,
                               rec: rbr_formats::replay::ReplayRecording| {
            let tv_cam =
                rbr_gameplay::TracksideTvCameraController::from_dls_or_driveline(Some(dls), &dl);
            let rrig = super::ReplayRig {
                stage_name: stage_name.to_string(),
                player: rbr_gameplay::ReplayPlayer::new(rec, false),
                driveline: dl,
                tv_driveline_proj: None,
                tv_driveline_cursor: rbr_gameplay::ReplayDrivelineCursor::default(),
                tv_cam,
                audio: None,
                surface_db: rbr_physics::SurfaceDatabase::default(),
                prev_replay_time_s: 0.0,
                prev_replay_pos_r: None,
                prev_replay_wheel_spin: [0.0; 4],
                prev_replay_gear: 2,
                gear_shift_timer_s: 0.0,
                weather_preset: rbr_formats::ini::TrackWeatherPreset::default_for(
                    rbr_formats::ini::WeatherPresetKind::Clear,
                    0.0,
                ),
                night_dusk: 0.0,
                headlights_on: false,
                replay_just_seeked: true,
                show_hud: false,
                dash_mode: super::HudDashMode::Off,
                clean_video: false,
                show_restore_pill: false,
                scrub_dragging: false,
                scrub_was_paused: false,
                theater_hovered: None,
                timeline: super::ReplayTimelineSummary::default(),
                last_tv_frame: None,
                virtual_mirror_enabled: false,
                digidash_layout: std::sync::Arc::new(super::DigidashLayout::default_1280()),
                minidash_layout: std::sync::Arc::new(super::MinidashLayout::default_1280()),
                audio_muted: true,
                cam_mode: super::DriveCameraMode::TracksideTv,
                smooth_cam_eye: glam::Vec3::ZERO,
                smooth_cam_target: glam::Vec3::ZERO,
            };
            make_headless_viewer_app(
                &root,
                tmp_saves.clone(),
                test_cli_args(root.clone()),
                None,
                Some(rrig),
            )
        };
        let frame_at = |t: f32, p: glam::Vec3, speed_kmh: f32, flags: u8| {
            rbr_formats::replay::ReplayFrame {
                time_s: t,
                car_origin_phys: [p.x, p.y, p.z + 0.45],
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh,
                engine_rpm: 3000.0,
                gear_idx: 3,
                surface_id: 0,
                flags,
                throttle: 0.5,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            }
        };

        // --- Part A: Shipped `Maps/track-10_O` long (279 -> 87 m) AND short (97.8 -> 87 m,
        //     10.841 m) `0x40` respawns through production `ViewerApp::update_frame`! ---
        let t10_base = root.join("Maps/track-10_O");
        let t10_dl = rbr_gameplay::DrivelineTrack::load_for_stage(&t10_base);
        assert!(!t10_dl.is_empty());
        let t10_dls =
            rbr_formats::dls::DlsFile::parse(&std::fs::read(t10_base.with_extension("dls")).unwrap())
                .unwrap();

        let (p_start, _) = t10_dl.sample_at_distance(86.967).unwrap();
        let (p_down, _) = t10_dl.sample_at_distance(279.140).unwrap();
        let mut ref_cam = rbr_gameplay::TracksideTvCameraController::from_dls_or_driveline(
            Some(&t10_dls),
            &t10_dl,
        );
        let start_tv = ref_cam.evaluate(
            86.967,
            p_start + glam::Vec3::new(0.0, 0.0, 0.45),
            glam::Vec3::ZERO,
            1.0 / 60.0,
        );
        ref_cam.reset();
        let down_tv = ref_cam.evaluate(
            279.140,
            p_down + glam::Vec3::new(0.0, 0.0, 0.45),
            glam::Vec3::ZERO,
            1.0 / 60.0,
        );
        assert_ne!(start_tv.active_cam_id, down_tv.active_cam_id);
        assert!(start_tv.eye_render.distance(down_tv.eye_render) > 50.0);

        let mut frames = Vec::new();
        let n_drive = 494usize; // 0.000 .. 16.433 s @ 30 Hz
        for i in 0..n_drive {
            let t = i as f32 / 30.0;
            let d = 86.967 + (279.140 - 86.967) * (i as f32 / (n_drive - 1) as f32);
            frames.push(frame_at(t, t10_dl.sample_at_distance(d).unwrap().0, 45.0, 0));
        }
        for i in 0..10usize {
            let t = (n_drive + i) as f32 / 30.0;
            let d = 86.967 + i as f32 * 0.2;
            let fl = if i == 0 {
                rbr_formats::replay::REPLAY_FLAG_RESET_TO_START
            } else {
                0
            };
            frames.push(frame_at(t, t10_dl.sample_at_distance(d).unwrap().0, 5.0, fl));
        }
        let t10_rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-10_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: frames.last().unwrap().time_s,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames,
        };

        // 1. Live playback through production `ViewerApp::update_frame`:
        let mut app = make_replay_app("track-10_O", t10_dl.clone(), &t10_dls, t10_rec.clone());
        let mut saw_downstage_cam = false;
        while app.replay_rig.as_ref().unwrap().player.time_s < 16.55 {
            app.update_frame(1.0 / 60.0);
            let rrig = app.replay_rig.as_ref().unwrap();
            let t = rrig.player.time_s;
            if (16.35..=16.43).contains(&t) {
                assert!(rrig.tv_driveline_proj.unwrap().distance_m > 260.0);
                assert!(app.camera.eye.distance(down_tv.eye_render) < 5.0);
                saw_downstage_cam = true;
            }
            if t >= 16.50 {
                let d = rrig.tv_driveline_proj.unwrap().distance_m;
                assert!(
                    (d - 86.967).abs() < 5.0,
                    "ViewerApp::update_frame live playback after 0x40 respawn must re-anchor near 86.97 m, got {d:.3} m"
                );
                assert!(
                    app.camera.eye.distance(start_tv.eye_render) < 5.0,
                    "ViewerApp::update_frame live playback after 0x40 respawn must move TV eye back to start camera ({:?}), got {:?}",
                    start_tv.eye_render,
                    app.camera.eye
                );
                break;
            }
        }
        assert!(saw_downstage_cam);

        // 2. Direct seek through production `ViewerApp::update_frame`:
        for seek_t in [16.455_f32, 16.50] {
            let rrig = app.replay_rig.as_mut().unwrap();
            rrig.player.time_s = seek_t;
            rrig.replay_just_seeked = true;
            app.update_frame(0.0);
            let d = app.replay_rig.as_ref().unwrap().tv_driveline_proj.unwrap().distance_m;
            assert!(
                (d - 86.967).abs() < 5.0,
                "ViewerApp::update_frame seek to {seek_t:.3}s must project near 86.97 m, got {d:.3} m"
            );
            assert!(
                app.camera.eye.distance(start_tv.eye_render) < 5.0,
                "ViewerApp::update_frame seek to {seek_t:.3}s must select start TV camera"
            );
        }

        // 3. Short 10.841 m `0x40` respawn (`97.808 -> 86.967 m`) through `ViewerApp::update_frame`:
        let (p_short_pre, _) = t10_dl.sample_at_distance(97.808).unwrap();
        let short_rec = rbr_formats::replay::ReplayRecording {
            header: t10_rec.header.clone(),
            frames: vec![
                frame_at(0.000, p_start, 20.0, 0),
                frame_at(0.500, p_short_pre, 25.0, 0),
                frame_at(
                    0.533,
                    p_start,
                    0.0,
                    rbr_formats::replay::REPLAY_FLAG_RESET_TO_START,
                ),
                frame_at(0.566, p_start, 5.0, 0),
            ],
        };
        let mut short_app = make_replay_app("track-10_O", t10_dl.clone(), &t10_dls, short_rec);
        {
            let rrig = short_app.replay_rig.as_mut().unwrap();
            rrig.player.time_s = 0.520; // >50% across short 10.841 m respawn interval
            rrig.replay_just_seeked = true;
        }
        short_app.update_frame(0.0);
        let short_d = short_app
            .replay_rig
            .as_ref()
            .unwrap()
            .tv_driveline_proj
            .unwrap()
            .distance_m;
        assert!(
            (short_d - 86.967).abs() < 1.0,
            "short 10.841 m 0x40 respawn in ViewerApp::update_frame must snap & re-anchor to 86.967 m, got {short_d:.3} m"
        );

        // --- Part B: Shipped Bergheim (`Maps/151-Bergheim/track-151_O`) Lap 2 CFH recovery at
        //     `1216.674 m` through production `ViewerApp::update_frame` (live playback + seek,
        //     both flagged `REPLAY_FLAG_RESET_ON_TRACK` and unflagged)! ---
        let berg_base = root.join("Maps/151-Bergheim/track-151_O");
        let berg_dl = rbr_gameplay::DrivelineTrack::load_for_stage(&berg_base);
        if !berg_dl.is_empty()
            && let Ok(berg_dls_bytes) = std::fs::read(berg_base.with_extension("dls"))
            && let Ok(berg_dls) = rbr_formats::dls::DlsFile::parse(&berg_dls_bytes)
        {
            let (p_cfh, tan_cfh) = berg_dl.sample_at_distance(1216.674).unwrap();
            let left_cfh = glam::Vec3::Z.cross(tan_cfh).normalize_or(glam::Vec3::X);
            let mut b_ref = rbr_gameplay::TracksideTvCameraController::from_dls_or_driveline(
                Some(&berg_dls),
                &berg_dl,
            );
            let lap2_tv = b_ref.evaluate(
                1216.674,
                p_cfh + glam::Vec3::new(0.0, 0.0, 0.45),
                glam::Vec3::ZERO,
                1.0 / 60.0,
            );
            b_ref.reset();
            let lap1_tv = b_ref.evaluate(
                569.013,
                p_cfh + glam::Vec3::new(0.0, 0.0, 0.45),
                glam::Vec3::ZERO,
                1.0 / 60.0,
            );
            assert_ne!(lap2_tv.active_cam_id, lap1_tv.active_cam_id);

            let init_d = berg_dl.samples().first().map_or(0.0, |s| s.distance_m);
            let mut base_frames = Vec::new();
            let mut t = 0.0_f32;
            let mut d = init_d;
            while d <= 1216.674 {
                base_frames.push(frame_at(t, berg_dl.sample_at_distance(d).unwrap().0, 60.0, 0));
                d += 6.0;
                t += 0.25;
            }
            for step in 1..=7 {
                base_frames.push(frame_at(t, p_cfh + left_cfh * (step as f32 * 4.5), 5.0, 0));
                t += 0.25;
            }
            let cfh_t = t;
            for flag in [rbr_formats::replay::REPLAY_FLAG_RESET_ON_TRACK, 0u8] {
                let mut f = base_frames.clone();
                f.push(frame_at(cfh_t, p_cfh, 0.0, flag));
                f.push(frame_at(cfh_t + 0.25, p_cfh + tan_cfh * 0.5, 5.0, 0));
                let rec = rbr_formats::replay::ReplayRecording {
                    header: rbr_formats::replay::ReplayHeader {
                        stage_spec: "Maps/151-Bergheim/track-151_O".to_string(),
                        car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                        physics_pack: "default".to_string(),
                        stage_time_s: cfh_t + 0.25,
                        penalties_s: 0.0,
                        sample_hz: 4.0,
                    },
                    frames: f,
                };
                let mut b_app =
                    make_replay_app("track-151_O", berg_dl.clone(), &berg_dls, rec);
                // First seek right before CFH, then advance live playback across CFH!
                {
                    let rrig = b_app.replay_rig.as_mut().unwrap();
                    rrig.player.time_s = cfh_t - 0.10;
                    rrig.replay_just_seeked = true;
                }
                b_app.update_frame(0.0);
                for _ in 0..12 {
                    b_app.update_frame(1.0 / 60.0);
                }
                let live_d = b_app
                    .replay_rig
                    .as_ref()
                    .unwrap()
                    .tv_driveline_proj
                    .unwrap()
                    .distance_m;
                assert!(
                    (live_d - 1216.674).abs() < 10.0,
                    "Bergheim Lap 2 CFH live playback (flag=0x{flag:02x}) must stay on Lap 2 (~1216.67 m), got {live_d:.3} m"
                );
                assert!(
                    b_app.camera.eye.distance(lap2_tv.eye_render) < 5.0,
                    "Bergheim Lap 2 CFH live playback must select Lap 2 TV camera ({:?}), got {:?}",
                    lap2_tv.eye_render,
                    b_app.camera.eye
                );
                // Direct seek past CFH:
                {
                    let rrig = b_app.replay_rig.as_mut().unwrap();
                    rrig.player.time_s = cfh_t + 0.10;
                    rrig.replay_just_seeked = true;
                }
                b_app.update_frame(0.0);
                let seek_d = b_app
                    .replay_rig
                    .as_ref()
                    .unwrap()
                    .tv_driveline_proj
                    .unwrap()
                    .distance_m;
                assert!(
                    (seek_d - 1216.674).abs() < 10.0,
                    "Bergheim Lap 2 CFH seek (flag=0x{flag:02x}) must stay on Lap 2 (~1216.67 m), got {seek_d:.3} m"
                );
                assert!(
                    b_app.camera.eye.distance(lap2_tv.eye_render) < 5.0,
                    "Bergheim Lap 2 CFH seek must select Lap 2 TV camera"
                );
            }

            // (B2) Bergheim long-arc CFH onto `693.593 m` from `767.442 m` (`73.85 m` delta,
            //      catches `±60 m` endpoint clipping onto `707.442 m` / camera `39119`!) AND from
            //      `752.0 m` (`58.4 m` delta, catches `±45 m` endpoint clipping!), asserting the
            //      authored TV camera (`39118`) and eye position on the VERY FIRST recovered frame
            //      at 10 Hz playback (3 recorded 30 Hz frames per update) and on seek!
            let (p_693, tan_693) = berg_dl.sample_at_distance(693.593).unwrap();
            let mut b693_ref = rbr_gameplay::TracksideTvCameraController::from_dls_or_driveline(
                Some(&berg_dls),
                &berg_dl,
            );
            let tv_693 = b693_ref.evaluate(
                693.593,
                p_693 + glam::Vec3::new(0.0, 0.0, 0.45),
                glam::Vec3::ZERO,
                0.0,
            );
            b693_ref.reset();
            let tv_707 = b693_ref.evaluate(
                707.442,
                p_693 + glam::Vec3::new(0.0, 0.0, 0.45),
                glam::Vec3::ZERO,
                0.0,
            );
            assert_ne!(
                tv_693.active_cam_id, tv_707.active_cam_id,
                "693.593 m and clipped 707.442 m must belong to distinct Bergheim TV camera zones"
            );
            assert!(
                tv_693.eye_render.distance(tv_707.eye_render) > 40.0,
                "693.593 m vs clipped 707.442 m TV cameras must have >40 m eye separation"
            );

            for &pre_arc in &[767.442_f32, 752.0_f32] {
                let (p_pre, _) = berg_dl.sample_at_distance(pre_arc).unwrap();
                assert!(
                    p_pre.distance(p_693) > 25.0,
                    "Bergheim {pre_arc} -> 693.593 requires >25 m 3D jump, got {:.3} m",
                    p_pre.distance(p_693)
                );
                let mut f30 = Vec::new();
                let mut t = 0.0_f32;
                let mut d = init_d;
                while d < pre_arc {
                    f30.push(frame_at(t, berg_dl.sample_at_distance(d).unwrap().0, 45.0, 0));
                    d = (d + 5.0).min(pre_arc);
                    t += 1.0 / 30.0;
                }
                f30.push(frame_at(t, p_pre, 5.0, 0));
                let cfh_t = t + 1.0 / 30.0;

                for flag in [rbr_formats::replay::REPLAY_FLAG_RESET_ON_TRACK, 0u8] {
                    let mut frames = f30.clone();
                    frames.push(frame_at(cfh_t, p_693, 0.0, flag));
                    for k in 1..=4 {
                        frames.push(frame_at(
                            cfh_t + (k as f32) / 30.0,
                            p_693 + tan_693 * (0.05 * k as f32),
                            2.0,
                            0,
                        ));
                    }
                    let rec = rbr_formats::replay::ReplayRecording {
                        header: rbr_formats::replay::ReplayHeader {
                            stage_spec: "Maps/151-Bergheim/track-151_O".to_string(),
                            car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                            physics_pack: "default".to_string(),
                            stage_time_s: cfh_t + 4.0 / 30.0,
                            penalties_s: 0.0,
                            sample_hz: 30.0,
                        },
                        frames,
                    };
                    let mut b693_app =
                        make_replay_app("track-151_O", berg_dl.clone(), &berg_dls, rec);

                    // 1. 10 Hz live playback (`dt = 0.10 s`, 3 recorded frames per update): check
                    //    the VERY FIRST recovered frame!
                    {
                        let rrig = b693_app.replay_rig.as_mut().unwrap();
                        rrig.player.time_s = cfh_t - 0.025;
                        rrig.replay_just_seeked = true;
                    }
                    b693_app.update_frame(0.0);
                    let pre_d = b693_app
                        .replay_rig
                        .as_ref()
                        .unwrap()
                        .tv_driveline_proj
                        .unwrap()
                        .distance_m;
                    assert!(
                        (pre_d - pre_arc).abs() < 2.0,
                        "Bergheim pre-CFH anchor must sit at ~{pre_arc:.1} m, got {pre_d:.3} m"
                    );
                    b693_app.update_frame(0.10);
                    let first_d = b693_app
                        .replay_rig
                        .as_ref()
                        .unwrap()
                        .tv_driveline_proj
                        .unwrap()
                        .distance_m;
                    assert!(
                        (first_d - 693.593).abs() < 2.0,
                        "Bergheim {pre_arc:.1} -> 693.593 FIRST recovered 10 Hz frame (flag=0x{flag:02x}) must project to ~693.59 m (not clipped endpoint), got {first_d:.3} m"
                    );
                    assert!(
                        b693_app.camera.eye.distance(tv_693.eye_render) < 1.0,
                        "Bergheim {pre_arc:.1} -> 693.593 FIRST recovered 10 Hz frame (flag=0x{flag:02x}) must select camera {} (eye error {:.3} m)",
                        tv_693.active_cam_id,
                        b693_app.camera.eye.distance(tv_693.eye_render)
                    );

                    // 2. First-frame step landing directly ON the reset timestamp (`cfh_t + 0.005`):
                    {
                        let rrig = b693_app.replay_rig.as_mut().unwrap();
                        rrig.player.time_s = cfh_t - 0.025;
                        rrig.replay_just_seeked = true;
                    }
                    b693_app.update_frame(0.0);
                    b693_app.update_frame(0.030);
                    let exact_d = b693_app
                        .replay_rig
                        .as_ref()
                        .unwrap()
                        .tv_driveline_proj
                        .unwrap()
                        .distance_m;
                    assert!(
                        (exact_d - 693.593).abs() < 1.0,
                        "Bergheim {pre_arc:.1} -> 693.593 exact reset frame (flag=0x{flag:02x}) must project to 693.593 m, got {exact_d:.3} m"
                    );
                    assert!(
                        b693_app.camera.eye.distance(tv_693.eye_render) < 1.0,
                        "Bergheim {pre_arc:.1} -> 693.593 exact reset frame (flag=0x{flag:02x}) must select camera {}",
                        tv_693.active_cam_id
                    );

                    // 3. Direct seek to `cfh_t + 0.075` (after `0x80` bit clears on sampled frame):
                    {
                        let rrig = b693_app.replay_rig.as_mut().unwrap();
                        rrig.player.time_s = cfh_t + 0.075;
                        rrig.replay_just_seeked = true;
                    }
                    b693_app.update_frame(0.0);
                    let seek_d = b693_app
                        .replay_rig
                        .as_ref()
                        .unwrap()
                        .tv_driveline_proj
                        .unwrap()
                        .distance_m;
                    assert!(
                        (seek_d - 693.593).abs() < 2.0,
                        "Bergheim {pre_arc:.1} -> 693.593 post-reset seek (flag=0x{flag:02x}) must project to ~693.59 m, got {seek_d:.3} m"
                    );
                    assert!(
                        b693_app.camera.eye.distance(tv_693.eye_render) < 1.0,
                        "Bergheim {pre_arc:.1} -> 693.593 post-reset seek (flag=0x{flag:02x}) must select camera {}",
                        tv_693.active_cam_id
                    );
                }
            }

            // (B3) Bergheim 10 Hz legacy cadence parity (`1405.049 m -> 1365.211 m`, unflagged):
            //      an adjacent 30 Hz recorded CFH jump is `25.4 m > 25.0 m`, while the single
            //      10 Hz display step spans only `24.4 m < 25.0 m` net displacement. Live 10 Hz
            //      playback must step crossed recorded frames and select camera `39123` (`1365.211 m`)
            //      matching 30 Hz playback and direct seek (never clamping at `1380.049 m` / `39124`!).
            {
                let (p_1365, tan_1365) = berg_dl.sample_at_distance(1365.211).unwrap();
                let (p_1405, _) = berg_dl.sample_at_distance(1405.049).unwrap();
                let mut b1365_ref = rbr_gameplay::TracksideTvCameraController::from_dls_or_driveline(
                    Some(&berg_dls),
                    &berg_dl,
                );
                let tv_1365 = b1365_ref.evaluate(
                    1365.211,
                    p_1365 + glam::Vec3::new(0.0, 0.0, 0.45),
                    glam::Vec3::ZERO,
                    0.0,
                );
                b1365_ref.reset();
                let tv_1380 = b1365_ref.evaluate(
                    1380.049,
                    p_1365 + glam::Vec3::new(0.0, 0.0, 0.45),
                    glam::Vec3::ZERO,
                    0.0,
                );
                assert_ne!(
                    tv_1365.active_cam_id, tv_1380.active_cam_id,
                    "1365.211 m and clamped 1380.049 m must belong to distinct Bergheim TV camera zones"
                );
                assert!(
                    tv_1365.eye_render.distance(tv_1380.eye_render) > 40.0,
                    "1365.211 m vs clamped 1380.049 m TV cameras must have >40 m eye separation"
                );

                // Drive continuously to `1405.049 m`, then step to `24.4 m -> 24.9 m -> 25.4 m`
                // away from `p_1365` along the `p_1365 -> p_1405` ray so the anchor remains near
                // `1405 m`, the 10 Hz net display step is `< 25 m`, and the adjacent 30 Hz CFH
                // jump is `> 25 m`.
                let ray = (p_1405 - p_1365).normalize();
                let p_off_0 = p_1365 + ray * 24.4;
                let p_off_1 = p_1365 + ray * 24.9;
                let p_off_2 = p_1365 + ray * 25.4;
                assert!(
                    p_off_0.distance(p_1365) < 25.0 && p_off_2.distance(p_1365) > 25.0,
                    "B3 precondition: 10 Hz net step must be <25 m ({:.3}) while adjacent 30 Hz jump is >25 m ({:.3})",
                    p_off_0.distance(p_1365),
                    p_off_2.distance(p_1365)
                );

                let mut f_leg = Vec::new();
                let mut t = 0.0_f32;
                let mut d = init_d;
                while d < 1405.049 {
                    f_leg.push(frame_at(t, berg_dl.sample_at_distance(d).unwrap().0, 45.0, 0));
                    d = (d + 5.0).min(1405.049);
                    t += 1.0 / 30.0;
                }
                // Walk smoothly from `p_1405` to `p_off_0` in <=3 m steps (keeping continuous anchor
                // around ~1400-1405 m without triggering any early jump).
                let approach_steps = ((p_1405.distance(p_off_0) / 2.5).ceil() as usize).max(1);
                for s in 0..=approach_steps {
                    let frac = s as f32 / approach_steps as f32;
                    f_leg.push(frame_at(t, p_1405.lerp(p_off_0, frac), 35.0, 0));
                    t += 1.0 / 30.0;
                }
                let t_10hz_start = t - 1.0 / 30.0; // exact timestamp of `p_off_0` (`24.4 m` from `p_1365`)
                f_leg.push(frame_at(t, p_off_1, 35.0, 0));
                t += 1.0 / 30.0;
                f_leg.push(frame_at(t, p_off_2, 35.0, 0));
                t += 1.0 / 30.0;
                let cfh_t = t;
                // Legacy UNFLAGGED CFH frame (`flags = 0`) jumping 25.4 m to `1365.211 m`!
                f_leg.push(frame_at(cfh_t, p_1365, 0.0, 0));
                for k in 1..=3 {
                    f_leg.push(frame_at(
                        cfh_t + (k as f32) / 30.0,
                        p_1365 + tan_1365 * (0.02 * k as f32),
                        2.0,
                        0,
                    ));
                }
                let rec_leg = rbr_formats::replay::ReplayRecording {
                    header: rbr_formats::replay::ReplayHeader {
                        stage_spec: "Maps/151-Bergheim/track-151_O".to_string(),
                        car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                        physics_pack: "default".to_string(),
                        stage_time_s: cfh_t + 3.0 / 30.0,
                        penalties_s: 0.0,
                        sample_hz: 30.0,
                    },
                    frames: f_leg,
                };

                // 1. 10 Hz live playback (`dt = 0.10 s`, net display step 24.4 m < 25.0 m):
                let mut app_10hz =
                    make_replay_app("track-151_O", berg_dl.clone(), &berg_dls, rec_leg.clone());
                {
                    let rrig = app_10hz.replay_rig.as_mut().unwrap();
                    rrig.player.time_s = t_10hz_start;
                    rrig.replay_just_seeked = true;
                }
                app_10hz.update_frame(0.0);
                let pre_anchor = app_10hz
                    .replay_rig
                    .as_ref()
                    .unwrap()
                    .tv_driveline_proj
                    .unwrap()
                    .distance_m;
                assert!(
                    pre_anchor > 1395.0,
                    "B3 precondition: pre-CFH anchor must sit >1395 m so un-reanchored clamp would hit ~1380 m, got {pre_anchor:.3} m"
                );
                app_10hz.update_frame(0.10);
                let d_10hz = app_10hz
                    .replay_rig
                    .as_ref()
                    .unwrap()
                    .tv_driveline_proj
                    .unwrap()
                    .distance_m;
                assert!(
                    (d_10hz - 1365.211).abs() < 1.0,
                    "Bergheim legacy 10 Hz first recovered frame must land on 1365.211 m (not clamped ~1380 m), got {d_10hz:.3} m"
                );
                assert!(
                    app_10hz.camera.eye.distance(tv_1365.eye_render) < 1.0,
                    "Bergheim legacy 10 Hz first recovered frame must select camera {} (eye error {:.3} m)",
                    tv_1365.active_cam_id,
                    app_10hz.camera.eye.distance(tv_1365.eye_render)
                );

                // 2. 10 Hz forward-snap (`t = cfh_t - 0.005`, snaps before `cfh_t`, net 24.4 m < 25 m)
                //    followed by a step crossing `cfh_t`:
                let mut app_snap =
                    make_replay_app("track-151_O", berg_dl.clone(), &berg_dls, rec_leg.clone());
                {
                    let rrig = app_snap.replay_rig.as_mut().unwrap();
                    rrig.player.time_s = t_10hz_start;
                    rrig.replay_just_seeked = true;
                }
                app_snap.update_frame(0.0);
                app_snap.update_frame((cfh_t - 0.005) - t_10hz_start);
                let d_snap = app_snap
                    .replay_rig
                    .as_ref()
                    .unwrap()
                    .tv_driveline_proj
                    .unwrap()
                    .distance_m;
                assert!(
                    (d_snap - 1365.211).abs() < 1.0
                        && app_snap.camera.eye.distance(tv_1365.eye_render) < 1.0,
                    "Bergheim legacy forward-snap before cfh_t must land on 1365.211 m / camera {}, got {d_snap:.3} m",
                    tv_1365.active_cam_id
                );
                app_snap.update_frame(0.02);
                let d_after_snap = app_snap
                    .replay_rig
                    .as_ref()
                    .unwrap()
                    .tv_driveline_proj
                    .unwrap()
                    .distance_m;
                assert!(
                    (d_after_snap - 1365.211).abs() < 1.0,
                    "Bergheim step crossing cfh_t after forward-snap must remain on 1365.211 m, got {d_after_snap:.3} m"
                );

                // 3. 30 Hz live playback & direct seek at the exact same timestamp must agree:
                let mut app_30hz =
                    make_replay_app("track-151_O", berg_dl.clone(), &berg_dls, rec_leg);
                {
                    let rrig = app_30hz.replay_rig.as_mut().unwrap();
                    rrig.player.time_s = t_10hz_start;
                    rrig.replay_just_seeked = true;
                }
                app_30hz.update_frame(0.0);
                for _ in 0..3 {
                    app_30hz.update_frame(1.0 / 30.0);
                }
                let d_30hz = app_30hz
                    .replay_rig
                    .as_ref()
                    .unwrap()
                    .tv_driveline_proj
                    .unwrap()
                    .distance_m;
                assert!(
                    (d_30hz - d_10hz).abs() < 0.2
                        && app_30hz.camera.eye.distance(tv_1365.eye_render) < 1.0,
                    "Bergheim legacy 10 Hz ({d_10hz:.3} m) and 30 Hz ({d_30hz:.3} m) playback must agree"
                );
                {
                    let rrig = app_30hz.replay_rig.as_mut().unwrap();
                    rrig.player.time_s = t_10hz_start + 0.10;
                    rrig.replay_just_seeked = true;
                }
                app_30hz.update_frame(0.0);
                let d_seek = app_30hz
                    .replay_rig
                    .as_ref()
                    .unwrap()
                    .tv_driveline_proj
                    .unwrap()
                    .distance_m;
                assert!(
                    (d_seek - d_10hz).abs() < 0.2
                        && app_30hz.camera.eye.distance(tv_1365.eye_render) < 1.0,
                    "Bergheim legacy 10 Hz ({d_10hz:.3} m) and direct seek ({d_seek:.3} m) must agree"
                );
            }

            // (B4) Bergheim off-road bend-cut (`d = 675 m -> [-396.439, -423.746, 66.444] -> 705 m`)
            //      across cameras `39118 -> 39119`: proves exact bit-for-bit live-vs-seek parity
            //      across ALL 5 cadences (`10, 20, 30, 60, 120 Hz`) at EVERY render tick, including
            //      ticks where a mismatched `25 m` vs `13 m` final projection window would cause a
            //      `63.565 m` camera eye discrepancy!
            {
                let (p_675, _) = berg_dl.sample_at_distance(675.0).unwrap();
                let (p_705, _) = berg_dl.sample_at_distance(705.0).unwrap();
                let p_cut_mid = glam::Vec3::new(-396.439_45, -423.746_25, 66.444_42 - 0.45);
                let mut f_cut = Vec::new();
                let mut t = 0.0_f32;
                let mut d = init_d;
                while d < 675.0 {
                    f_cut.push(frame_at(t, berg_dl.sample_at_distance(d).unwrap().0, 48.0, 0));
                    d = (d + 5.0).min(675.0);
                    t += 1.0 / 30.0;
                }
                let cut_start_t = t;
                // Step smoothly at ~0.44 m per 30 Hz frame (~47.5 km/h) from `p_675` through
                // `p_cut_mid` and out to `p_705`.
                for &(a, b) in &[(p_675, p_cut_mid), (p_cut_mid, p_705)] {
                    let seg_steps = ((a.distance(b) / 0.44).ceil() as usize).max(1);
                    for s in 1..=seg_steps {
                        let frac = s as f32 / seg_steps as f32;
                        f_cut.push(frame_at(t, a.lerp(b, frac), 47.4, 0));
                        t += 1.0 / 30.0;
                    }
                }
                let cut_end_t = t - 1.0 / 30.0;
                let rec_cut = rbr_formats::replay::ReplayRecording {
                    header: rbr_formats::replay::ReplayHeader {
                        stage_spec: "Maps/151-Bergheim/track-151_O".to_string(),
                        car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                        physics_pack: "default".to_string(),
                        stage_time_s: cut_end_t,
                        penalties_s: 0.0,
                        sample_hz: 30.0,
                    },
                    frames: f_cut,
                };

                // Precondition: confirm this trajectory genuinely crosses the critical bend where
                // a mismatched `(15, 25)` vs `(8, 13)` window causes a >10 m arc & >40 m camera
                // split (catching any future reintroduction of asymmetric live vs seek windows!).
                let mut saw_sensitive_tick = false;
                let mut pre_cursor = rbr_gameplay::ReplayDrivelineCursor::default();
                let mut ref_tv = rbr_gameplay::TracksideTvCameraController::from_dls_or_driveline(
                    Some(&berg_dls),
                    &berg_dl,
                );
                let mut probe_t = cut_start_t;
                while probe_t <= cut_end_t {
                    let sample = rec_cut.sample_at(probe_t).unwrap();
                    let pos = glam::Vec3::from(sample.car_origin_phys);
                    let (disp, _) = berg_dl.advance_replay_cursor(
                        &rec_cut.frames,
                        probe_t,
                        pos,
                        sample.flags,
                        &mut pre_cursor,
                        false,
                    );
                    if let Some(rec_p) = pre_cursor.recorded_proj {
                        let wide = berg_dl.project_continuous(pos, rec_p, 15.0, 25.0);
                        if (wide.distance_m - disp.distance_m).abs() > 10.0 {
                            ref_tv.reset();
                            let tv_disp = ref_tv.evaluate(disp.distance_m, pos, glam::Vec3::ZERO, 0.0);
                            ref_tv.reset();
                            let tv_wide = ref_tv.evaluate(wide.distance_m, pos, glam::Vec3::ZERO, 0.0);
                            if tv_disp.active_cam_id != tv_wide.active_cam_id
                                && tv_disp.eye_render.distance(tv_wide.eye_render) > 40.0
                            {
                                saw_sensitive_tick = true;
                                break;
                            }
                        }
                    }
                    probe_t += 0.05;
                }
                assert!(
                    saw_sensitive_tick,
                    "B4 precondition: Bergheim curve-cut trajectory must exercise the 39118/39119 window-sensitive region"
                );

                // Verify live playback vs direct seek agree bit-for-bit across all 5 cadences!
                let mut seek_app =
                    make_replay_app("track-151_O", berg_dl.clone(), &berg_dls, rec_cut.clone());
                for &hz in &[10.0_f32, 20.0, 30.0, 60.0, 120.0] {
                    let dt = 1.0 / hz;
                    let mut live_app =
                        make_replay_app("track-151_O", berg_dl.clone(), &berg_dls, rec_cut.clone());
                    {
                        let rrig = live_app.replay_rig.as_mut().unwrap();
                        rrig.player.time_s = cut_start_t;
                        rrig.replay_just_seeked = true;
                    }
                    live_app.update_frame(0.0);
                    while live_app.replay_rig.as_ref().unwrap().player.time_s + dt < cut_end_t {
                        live_app.update_frame(dt);
                        let now_t = live_app.replay_rig.as_ref().unwrap().player.time_s;
                        let live_d = live_app
                            .replay_rig
                            .as_ref()
                            .unwrap()
                            .tv_driveline_proj
                            .unwrap()
                            .distance_m;
                        let live_eye = live_app.camera.eye;

                        {
                            let srig = seek_app.replay_rig.as_mut().unwrap();
                            srig.player.time_s = now_t;
                            srig.replay_just_seeked = true;
                        }
                        seek_app.update_frame(0.0);
                        let seek_d = seek_app
                            .replay_rig
                            .as_ref()
                            .unwrap()
                            .tv_driveline_proj
                            .unwrap()
                            .distance_m;
                        let seek_eye = seek_app.camera.eye;
                        assert!(
                            (live_d - seek_d).abs() < 1e-4,
                            "Bergheim curve-cut live ({live_d:.4} m) vs seek ({seek_d:.4} m) diverged at {hz:.0} Hz t={now_t:.6}s"
                        );
                        assert!(
                            live_eye.distance(seek_eye) < 1e-3,
                            "Bergheim curve-cut TV camera eye diverged by {:.3} m at {hz:.0} Hz t={now_t:.6}s",
                            live_eye.distance(seek_eye)
                        );
                    }
                }
            }
        }

        // --- Part C: Shipped `Maps/track-88_M` (`A9`):
        //     (1) Legacy UNFLAGGED CFH at `257.322 m` (`30.1 m` jump whose destination lies only
        //         `12.1 m` from spawn) must keep `~257.32 m` in BOTH live playback and seek.
        //     (2) Explicit `REPLAY_FLAG_RESET_TO_START` respawn from `505.7 m` back to `9.859 m`
        //         (only `5.68 m` in 3D space — strictly `< 25 m`!) must re-anchor to `9.859 m`
        //         in BOTH live playback and seek (catches removing explicit Start-marker handling!).
        //     (3) Live `ViewerApp::trigger_call_for_help` AND spectator recovery in `update_frame`
        //         must each emit a `REPLAY_FLAG_RESET_ON_TRACK` frame in `rig.recorder`! ---
        let t88_base = root.join("Maps/track-88_M");
        let t88_dl = rbr_gameplay::DrivelineTrack::load_for_stage(&t88_base);
        let t88_dls =
            rbr_formats::dls::DlsFile::parse(&std::fs::read(t88_base.with_extension("dls")).unwrap())
                .unwrap();
        let (p_88_start, _) = t88_dl.sample_at_distance(9.859).unwrap();
        let (p_88_257, tan_88_257) = t88_dl.sample_at_distance(257.322).unwrap();
        let left_88_257 = glam::Vec3::Z.cross(tan_88_257).normalize_or(glam::Vec3::X);

        // (C1) Legacy unflagged CFH near Start on `track-88_M`:
        {
            let mut f = Vec::new();
            let mut t = 0.0_f32;
            let mut d = 9.859_f32;
            while d <= 257.322 {
                f.push(frame_at(t, t88_dl.sample_at_distance(d).unwrap().0, 45.0, 0));
                d += 4.0;
                t += 0.25;
            }
            for step in 1..=7 {
                f.push(frame_at(t, p_88_257 + left_88_257 * (step as f32 * 4.3), 5.0, 0));
                t += 0.25;
            }
            let cfh_t = t;
            f.push(frame_at(cfh_t, p_88_257, 0.0, 0)); // unflagged!
            f.push(frame_at(cfh_t + 0.25, p_88_257 + tan_88_257 * 0.5, 5.0, 0));
            let rec = rbr_formats::replay::ReplayRecording {
                header: rbr_formats::replay::ReplayHeader {
                    stage_spec: "Maps/track-88_M".to_string(),
                    car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                    physics_pack: "default".to_string(),
                    stage_time_s: cfh_t + 0.25,
                    penalties_s: 0.0,
                    sample_hz: 4.0,
                },
                frames: f,
            };
            let mut app88 = make_replay_app("track-88_M", t88_dl.clone(), &t88_dls, rec);
            {
                let rrig = app88.replay_rig.as_mut().unwrap();
                // Start before the `0.25 s` interval midpoint (`t = 0.20 < 0.5`) so live playback
                // genuinely crosses the unflagged 30.1 m CFH jump in the non-discontinuity path.
                rrig.player.time_s = cfh_t - 0.20;
                rrig.replay_just_seeked = true;
            }
            app88.update_frame(0.0);
            let pre_cfh_pos = app88
                .replay_rig
                .as_ref()
                .unwrap()
                .tv_driveline_cursor
                .recorded_pos
                .unwrap();
            assert!(
                pre_cfh_pos.distance(p_88_257) > 25.0,
                "pre-CFH pose must still be >25 m away from recovery point before crossing cfh_t, got {:.3} m",
                pre_cfh_pos.distance(p_88_257)
            );
            for _ in 0..18 {
                app88.update_frame(1.0 / 60.0);
            }
            let live_d = app88.replay_rig.as_ref().unwrap().tv_driveline_proj.unwrap().distance_m;
            assert!(
                (live_d - 257.322).abs() < 2.0,
                "track-88_M legacy unflagged CFH live playback must retain ~257.32 m, got {live_d:.3} m"
            );
            {
                let rrig = app88.replay_rig.as_mut().unwrap();
                rrig.player.time_s = cfh_t + 0.10;
                rrig.replay_just_seeked = true;
            }
            app88.update_frame(0.0);
            let seek_d = app88.replay_rig.as_ref().unwrap().tv_driveline_proj.unwrap().distance_m;
            assert!(
                (seek_d - 257.322).abs() < 2.0,
                "track-88_M legacy unflagged CFH seek must retain ~257.32 m, got {seek_d:.3} m"
            );
        }

        // (C2) Explicit `REPLAY_FLAG_RESET_TO_START` respawn across overlapping Start/Finish
        //      (`505.7 m -> 9.859 m`, only `5.68 m` in 3D space!) at 30 Hz cadence, tested at
        //      `respawn_t + 0.075` AFTER the sampled frame's `0x40` bit has cleared so BOTH the
        //      live crossed-frame scan (`frames[lo..hi]`) AND seek-prefix scan
        //      (`project_replay_frames_continuous`) are independently required:
        {
            let (_, tan_88_start) = t88_dl.sample_at_distance(9.859).unwrap();
            let mut f = Vec::new();
            let mut t = 0.0_f32;
            let mut d = 9.859_f32;
            while d <= 505.7 {
                f.push(frame_at(t, t88_dl.sample_at_distance(d).unwrap().0, 45.0, 0));
                d += 1.0;
                t += 1.0 / 30.0;
            }
            let respawn_t = t;
            f.push(frame_at(
                respawn_t,
                p_88_start,
                0.0,
                rbr_formats::replay::REPLAY_FLAG_RESET_TO_START,
            ));
            for k in 1..=4 {
                f.push(frame_at(
                    respawn_t + (k as f32) / 30.0,
                    p_88_start + tan_88_start * (0.05 * k as f32),
                    2.0,
                    0,
                ));
            }
            let rec = rbr_formats::replay::ReplayRecording {
                header: rbr_formats::replay::ReplayHeader {
                    stage_spec: "Maps/track-88_M".to_string(),
                    car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                    physics_pack: "default".to_string(),
                    stage_time_s: respawn_t + 4.0 / 30.0,
                    penalties_s: 0.0,
                    sample_hz: 30.0,
                },
                frames: f,
            };
            // Precondition: at `respawn_t + 0.075`, `sample_at` no longer carries `0x40`!
            assert!(
                !rec.sample_at(respawn_t + 0.075)
                    .unwrap()
                    .is_reset_to_start(),
                "C2 probe timestamp must sit after the sampled 0x40 flag clears"
            );
            let mut app88_r = make_replay_app("track-88_M", t88_dl.clone(), &t88_dls, rec);
            {
                let rrig = app88_r.replay_rig.as_mut().unwrap();
                // Start before the 30 Hz snap midpoint (`respawn_t - 0.025`), still at `~505.7 m`.
                rrig.player.time_s = respawn_t - 0.025;
                rrig.replay_just_seeked = true;
            }
            app88_r.update_frame(0.0);
            let pre_respawn_d = app88_r
                .replay_rig
                .as_ref()
                .unwrap()
                .tv_driveline_proj
                .unwrap()
                .distance_m;
            assert!(
                pre_respawn_d > 480.0,
                "pre-respawn frame must stay near ~505.7 m before crossing respawn_t, got {pre_respawn_d:.3} m"
            );
            // Single coarse 10 Hz live step jumps across `respawn_t` directly to `respawn_t + 0.075`
            // (where `pose_flags == 0`), exercising the live crossed-frame scan independently!
            app88_r.update_frame(0.10);
            let live_d = app88_r
                .replay_rig
                .as_ref()
                .unwrap()
                .tv_driveline_proj
                .unwrap()
                .distance_m;
            assert!(
                (live_d - 9.859).abs() < 5.0,
                "explicit REPLAY_FLAG_RESET_TO_START across 5.68 m loop gap must re-anchor to ~9.86 m in live 10 Hz playback after 0x40 clears, got {live_d:.3} m"
            );
            // Direct seek to `respawn_t + 0.075` (where `pose_flags == 0`), exercising the
            // seek-prefix `project_replay_frames_continuous` Start handler independently!
            {
                let rrig = app88_r.replay_rig.as_mut().unwrap();
                rrig.player.time_s = respawn_t + 0.075;
                rrig.replay_just_seeked = true;
            }
            app88_r.update_frame(0.0);
            let seek_d = app88_r
                .replay_rig
                .as_ref()
                .unwrap()
                .tv_driveline_proj
                .unwrap()
                .distance_m;
            assert!(
                (seek_d - 9.859).abs() < 5.0,
                "explicit REPLAY_FLAG_RESET_TO_START across 5.68 m loop gap must re-anchor to ~9.86 m on seek after 0x40 clears, got {seek_d:.3} m"
            );
        }

        // (C3) Live viewer recovery producers (`trigger_call_for_help` + real physics spectator-zone
        //      recovery inside `ViewerApp::update_frame`) must each emit one
        //      `REPLAY_FLAG_RESET_ON_TRACK` frame!
        {
            let mut cli = test_cli_args(root.clone());
            cli.stage = Some("Maps/track-88_M".to_string());
            cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
            cli.drive = true;
            cli.no_countdown = true;
            cli.no_audio = true;
            cli.no_hud = true;
            let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build track-88 rig");
            let mut live_app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);
            live_app.update_frame(0.05); // frame 0 baseline
            let count_marks = |app: &super::ViewerApp| {
                app.rig
                    .as_ref()
                    .unwrap()
                    .recorder
                    .finish(1.0, 0.0)
                    .frames
                    .iter()
                    .filter(|f| f.is_reset_on_track())
                    .count()
            };
            assert_eq!(count_marks(&live_app), 0);

            live_app.trigger_call_for_help();
            live_app.update_frame(0.05);
            assert_eq!(
                count_marks(&live_app),
                1,
                "ViewerApp::trigger_call_for_help must emit one REPLAY_FLAG_RESET_ON_TRACK frame"
            );

            // Place the car 8 m off-track inside a real SpectatorZone volume so 300 Hz physics in
            // `rig.sim.update` genuinely raises `spectator_zone_hit = true` and `ViewerApp::update_frame`
            // runs the real spectator-recovery + `rig.recorder.mark_reset_on_track()` path.
            {
                let r = live_app.rig.as_mut().unwrap();
                let off_pos = p_88_257 + left_88_257 * 8.0;
                r.sim.reset_to_pose(&r.stage_collision, off_pos, tan_88_257, false);
                let cog = r.sim.state.cog_pos_phys;
                r.stage_collision.add_synthetic_prop_box(
                    cog - glam::Vec3::splat(2.0),
                    cog + glam::Vec3::splat(2.0),
                    200,
                    rbr_physics::CollisionObjectKind::SpectatorZone { prop_id: 999 },
                );
                r.spectator_reset_cooldown_s = 0.0;
            }
            live_app.update_frame(0.05);
            assert!(
                live_app.rig.as_ref().unwrap().spectator_reset_cooldown_s > 0.0,
                "ViewerApp::update_frame must have fired spectator recovery and armed cooldown"
            );
            assert_eq!(
                count_marks(&live_app),
                2,
                "ViewerApp::update_frame spectator recovery must emit one REPLAY_FLAG_RESET_ON_TRACK frame"
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn section4_outer2_g2_viewer_telemetry_cfh_and_campaign_points() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.exists() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s4_outer2_g2_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).expect("create tmp saves");

        // 1. G2-1 viewer car_index wiring across car switch (`Cars.ini` slot 0 XSARA -> slot 5 impreza03).
        {
            let mut cli0 = test_cli_args(root.clone());
            cli0.stage = Some("Maps/track-88_M".to_string());
            cli0.car = Some("Cars/XSARA/XSARA.sgc".to_string());
            cli0.drive = true;
            cli0.no_countdown = true;
            cli0.no_audio = true;
            cli0.no_hud = true;
            let (_s0, rig0) = super::build_scene_and_rig(&cli0, None).expect("build XSARA rig");
            let r0 = rig0.expect("XSARA rig");
            let pkt0 = rbr_gameplay::NgpTelemetryPacket::from_live(
                &r0.session,
                &r0.sim.state,
                &rbr_physics::CarInputs::default(),
                None,
                None,
                1.0 / 60.0,
            );
            let wire0 = pkt0.encode_le();
            assert_eq!(i32::from_le_bytes(wire0[56..60].try_into().unwrap()), 0);

            let mut cli5 = cli0.clone();
            cli5.car = Some("Cars/impreza03/impreza03.sgc".to_string());
            let (_s5, rig5) = super::build_scene_and_rig(&cli5, None).expect("build impreza03 rig");
            let r5 = rig5.expect("impreza03 rig");
            let pkt5 = rbr_gameplay::NgpTelemetryPacket::from_live(
                &r5.session,
                &r5.sim.state,
                &rbr_physics::CarInputs::default(),
                None,
                None,
                1.0 / 60.0,
            );
            let wire5 = pkt5.encode_le();
            assert_eq!(
                i32::from_le_bytes(wire5[56..60].try_into().unwrap()),
                5,
                "changing car to Cars/impreza03/impreza03.sgc must emit Cars.ini slot 5 at wire offset 56"
            );
        }

        // 2. G2-1 / G2-2 viewer live CFH speed gate, retail 1.0 s pending wire clock (for both
        //    manual CFH and real physics SpectatorZone recovery), and REAL `MenuCommand::LaunchDrive`
        //    Championship Season Tier 2 (+20 s) / Tier 3 (+35 s) wiring.
        {
            let wire_race_time = |r: &super::DrivingRig| -> f32 {
                let wire = rbr_gameplay::NgpTelemetryPacket::from_live(
                    &r.session,
                    &r.sim.state,
                    &rbr_physics::CarInputs::default(),
                    None,
                    None,
                    0.05,
                )
                .encode_le();
                f32::from_le_bytes(wire[12..16].try_into().unwrap())
            };

            let mut cli = test_cli_args(root.clone());
            cli.stage = Some("Maps/track-88_M".to_string());
            cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
            cli.drive = true;
            cli.no_countdown = true;
            cli.no_audio = true;
            cli.no_hud = true;
            let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build track-88 rig");
            let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);
            app.update_frame(0.05);

            // Inject 200 km/h horizontal velocity -> ViewerApp::trigger_call_for_help must reject.
            let pos_before = {
                let r = app.rig.as_mut().unwrap();
                r.sim.state.linear_vel_phys = glam::Vec3::new(0.0, -55.56, 0.0);
                r.sim.state.cog_pos_phys
            };
            app.trigger_call_for_help();
            {
                let r = app.rig.as_ref().unwrap();
                assert_eq!(r.session.resets_count, 0, "high-speed CFH must not increment resets_count");
                assert!((r.session.penalties_s - 0.0).abs() < 1e-6, "high-speed CFH must add 0 penalty");
                assert_eq!(r.sim.state.cog_pos_phys, pos_before, "high-speed CFH must not teleport car");
            }
            // Inject vertical-only 2.0 m/s -> must also reject.
            app.rig.as_mut().unwrap().sim.state.linear_vel_phys = glam::Vec3::new(0.0, 0.0, 2.0);
            app.trigger_call_for_help();
            assert_eq!(app.rig.as_ref().unwrap().session.resets_count, 0);

            // (a) Manual CFH at rest -> pending through 0.00..0.95 s, charges +10 s at 1.00 s.
            app.rig.as_mut().unwrap().sim.state.linear_vel_phys = glam::Vec3::ZERO;
            app.trigger_call_for_help();
            {
                let r = app.rig.as_ref().unwrap();
                assert_eq!(r.session.resets_count, 1);
                assert!((r.session.penalties_s - 0.0).abs() < 1e-6);
                assert!((wire_race_time(r) - r.session.race_time_s).abs() < 1e-5);
            }
            // First post-CFH frame (0.05 s) and through 0.95 s (19 * 0.05 s): wire[12] stays raw.
            for frame in 1..=19 {
                app.update_frame(0.05);
                let r = app.rig.as_ref().unwrap();
                assert!(
                    (r.session.penalties_s - 0.0).abs() < 1e-6,
                    "manual CFH must stay uncharged on post-recovery frame {frame}"
                );
                assert!(
                    (wire_race_time(r) - r.session.race_time_s).abs() < 1e-4,
                    "wire[12] must not include CFH penalty before 1.0 s (frame {frame})"
                );
            }
            // Frame 20 crosses 1.00 s -> charges exact +10 s on both session and wire[12]!
            app.update_frame(0.05);
            {
                let r = app.rig.as_ref().unwrap();
                assert!(
                    (r.session.penalties_s - 10.0).abs() < 1e-4,
                    "default Safe/Off CFH must charge +10 s at 1.0 s crossing, got {}",
                    r.session.penalties_s
                );
                assert!((wire_race_time(r) - (r.session.race_time_s + 10.0)).abs() < 1e-4);
            }

            // (b) Real physics SpectatorZone recovery inside `ViewerApp::update_frame`:
            //     pending on trigger frame & through 0.95 s, charges +10 s at 1.00 s crossing!
            {
                let r = app.rig.as_mut().unwrap();
                let cog = r.sim.state.cog_pos_phys;
                r.stage_collision.add_synthetic_prop_box(
                    cog - glam::Vec3::splat(2.0),
                    cog + glam::Vec3::splat(2.0),
                    201,
                    rbr_physics::CollisionObjectKind::SpectatorZone { prop_id: 998 },
                );
                r.spectator_reset_cooldown_s = 0.0;
            }
            app.update_frame(0.05);
            {
                let r = app.rig.as_ref().unwrap();
                assert!(
                    r.spectator_reset_cooldown_s > 0.0,
                    "ViewerApp::update_frame must trigger real SpectatorZone recovery"
                );
                assert!(
                    (r.session.penalties_s - 10.0).abs() < 1e-4,
                    "spectator recovery must NOT charge immediately on trigger frame"
                );
                assert!((wire_race_time(r) - (r.session.race_time_s + 10.0)).abs() < 1e-4);
            }
            for frame in 1..=19 {
                app.update_frame(0.05);
                let r = app.rig.as_ref().unwrap();
                assert!(
                    (r.session.penalties_s - 10.0).abs() < 1e-4,
                    "spectator recovery must stay uncharged on frame {frame} (< 1.0 s)"
                );
                assert!((wire_race_time(r) - (r.session.race_time_s + 10.0)).abs() < 1e-4);
            }
            app.update_frame(0.05);
            {
                let r = app.rig.as_ref().unwrap();
                assert!(
                    (r.session.penalties_s - 20.0).abs() < 1e-4,
                    "spectator recovery must charge +10 s at 1.0 s crossing (10 + 10 = 20), got {}",
                    r.session.penalties_s
                );
                assert!((wire_race_time(r) - (r.session.race_time_s + 20.0)).abs() < 1e-4);
            }

            // (c) Real `MenuCommand::LaunchDrive` Championship Season Tier 2 (+20 s) and Tier 3
            //     (+35 s) wiring via `ViewerApp::execute_menu_command_headless` (never calling
            //     `set_outside_assistance_rule` directly in the test!).
            for (tier, expected_pen) in [(2u8, 20.0_f32), (3u8, 35.0_f32)] {
                app.menu.active_tab = super::MenuTab::Rally;
                app.menu.selected_rally_idx = 0;
                app.menu.season_tier = tier;
                app.menu.active_campaign = None;
                app.menu.countdown_enabled = false;
                let cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
                assert!(
                    matches!(cmd, super::MenuCommand::LaunchDrive { .. }),
                    "Rally Enter for tier {tier} must emit LaunchDrive"
                );
                assert!(!app.execute_menu_command_headless(cmd));
                assert_eq!(
                    app.rig.as_ref().unwrap().session.assistance_rule,
                    rbr_gameplay::OutsideAssistanceRule::SeasonTier(tier),
                    "MenuCommand::LaunchDrive must assign SeasonTier({tier}) onto rig.session"
                );
                app.update_frame(0.05);
                app.rig.as_mut().unwrap().sim.state.linear_vel_phys = glam::Vec3::ZERO;
                app.trigger_call_for_help();
                // 1st post-CFH frame (0.05 s) and through 0.95 s: wire[12] stays at raw elapsed!
                app.update_frame(0.05);
                {
                    let r = app.rig.as_ref().unwrap();
                    assert!(
                        (r.session.penalties_s - 0.0).abs() < 1e-6,
                        "tier {tier} CFH must not charge at 50 ms post-recovery"
                    );
                    assert!(
                        (wire_race_time(r) - r.session.race_time_s).abs() < 1e-4,
                        "tier {tier} wire[12] must equal raw clock ({}) at 50 ms, got {}",
                        r.session.race_time_s,
                        wire_race_time(r)
                    );
                }
                for _ in 2..=19 {
                    app.update_frame(0.05);
                }
                assert!(
                    (app.rig.as_ref().unwrap().session.penalties_s - 0.0).abs() < 1e-6,
                    "tier {tier} CFH must still be pending at 0.95 s"
                );
                app.update_frame(0.05);
                {
                    let r = app.rig.as_ref().unwrap();
                    assert!(
                        (r.session.penalties_s - expected_pen).abs() < 1e-4,
                        "tier {tier} launched via LaunchDrive must charge +{expected_pen} s at 1.0 s, got {}",
                        r.session.penalties_s
                    );
                    assert!(
                        (wire_race_time(r) - (r.session.race_time_s + expected_pen)).abs() < 1e-4
                    );
                }
            }
        }

        // 3. G2-4 real launcher Enter -> commit -> finish Championship points carryover across
        //    Canberra (rally 0) -> England (rally 1) + on-disk `campaign.ini` persistence + wrap reset.
        {
            let mut menu = super::LauncherMenu::new(
                &root,
                tmp_saves.clone(),
                None,
                None,
                "dry",
                false,
                true,
            );
            menu.active_tab = super::MenuTab::Rally;
            menu.selected_rally_idx = 0;
            menu.season_tier = 1;
            menu.active_campaign = None;

            let complete_stage = |menu: &mut super::LauncherMenu, time_s: f32| {
                let cmd = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
                let stage_spec = match cmd {
                    super::MenuCommand::LaunchDrive { stage_spec, .. } => stage_spec,
                    other => panic!("expected LaunchDrive on Rally Enter, got {other:?}"),
                };
                let tok = menu.commit_launched_drive();
                menu.submit_finish(
                    &stage_spec,
                    time_s,
                    0.0,
                    None,
                    None,
                    "XSARA",
                    None,
                    rbr_physics::VehicleDamageState::default(),
                    None,
                    tok,
                );
                // If Service Park opened after this stage, commit it via Enter so next stage can launch.
                if menu
                    .active_campaign
                    .as_ref()
                    .is_some_and(|c| c.active_service_park.is_some())
                {
                    let sp_cmd = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
                    assert!(matches!(sp_cmd, super::MenuCommand::None));
                }
            };

            // Launch and complete every stage of Rally 0 (Canberra) with fast player times (P1 = 10 pts).
            complete_stage(&mut menu, 60.0);
            let r0_len = menu.active_campaign.as_ref().unwrap().itinerary.len();
            for _ in 1..r0_len {
                complete_stage(&mut menu, 60.0);
            }
            let r0_camp = menu.active_campaign.as_ref().unwrap();
            assert!(r0_camp.rally_finished, "Rally 0 must be finished");
            let player_name = menu.active_profile_name().to_string();
            let top_ai_name = r0_camp
                .standings
                .iter()
                .find(|s| !s.is_player && !s.retired && s.championship_points == 8)
                .expect("expected P2 AI driver with 8 points after Rally 0")
                .driver_name
                .clone();
            assert_eq!(r0_camp.championship_points.get(&player_name), Some(&10));
            let saved_r0 =
                rbr_gameplay::RallyCampaign::load_saved_points(&tmp_saves.join("campaign.ini"));
            assert_eq!(saved_r0.get(&player_name), Some(&10));
            assert_eq!(saved_r0.get(&top_ai_name), Some(&8));

            // Advance via Enter to Rally 1 (England) and finish SS1 -> points must NOT be overwritten with 0!
            complete_stage(&mut menu, 60.0);
            let r1_mid = menu.active_campaign.as_ref().unwrap();
            assert_eq!(r1_mid.rally_index, 1);
            assert!(!r1_mid.rally_finished);
            assert_eq!(
                r1_mid.championship_points.get(&player_name),
                Some(&10),
                "in-memory season map must carry Rally 0 player points into Rally 1"
            );
            assert_eq!(
                r1_mid.standings.iter().find(|s| s.is_player).unwrap().championship_points,
                10,
                "Rally 1 standings must carry Rally 0 player points"
            );
            assert_eq!(
                r1_mid
                    .standings
                    .iter()
                    .find(|s| s.driver_name == top_ai_name)
                    .unwrap()
                    .championship_points,
                8
            );
            let saved_r1_ss1 =
                rbr_gameplay::RallyCampaign::load_saved_points(&tmp_saves.join("campaign.ini"));
            assert_eq!(
                saved_r1_ss1.get(&player_name),
                Some(&10),
                "England SS1 save_summary must not overwrite Canberra points with 0"
            );
            assert_eq!(saved_r1_ss1.get(&top_ai_name), Some(&8));

            // Finish remaining stages of Rally 1 -> cumulative player points must reach 20!
            let r1_len = r1_mid.itinerary.len();
            for _ in 1..r1_len {
                complete_stage(&mut menu, 60.0);
            }
            let r1_done = menu.active_campaign.as_ref().unwrap();
            assert!(r1_done.rally_finished);
            assert_eq!(r1_done.championship_points.get(&player_name), Some(&20));
            let saved_r1_done =
                rbr_gameplay::RallyCampaign::load_saved_points(&tmp_saves.join("campaign.ini"));
            assert_eq!(saved_r1_done.get(&player_name), Some(&20));

            // Wrapping past the final rally back to Rally 0 must start a fresh season at 0 points.
            let last_rally_idx = menu.season.rallies.len().saturating_sub(1);
            menu.selected_rally_idx = last_rally_idx;
            if let Some(c) = menu.active_campaign.as_mut() {
                c.rally_index = last_rally_idx;
                c.rally_finished = true;
            }
            let wrap_cmd = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
            assert!(matches!(wrap_cmd, super::MenuCommand::LaunchDrive { .. }));
            let _ = menu.commit_launched_drive();
            let fresh_s0 = menu.active_campaign.as_ref().unwrap();
            assert_eq!(fresh_s0.rally_index, 0);
            assert_eq!(fresh_s0.championship_points.get(&player_name).copied().unwrap_or(0), 0);
            assert_eq!(fresh_s0.standings.iter().find(|s| s.is_player).unwrap().championship_points, 0);

            // Profile-switch isolation: finishing Canberra as Alice, switching active profile to
            // Bob through Controls, and finishing England SS1 as Bob must NOT leak Alice's or
            // Alice's AI points into Bob's campaign or `campaign.ini`!
            menu.profiles = vec![
                rbr_formats::profile::DriverProfile::new("Entry34 Alice"),
                rbr_formats::profile::DriverProfile::new("Entry34 Bob"),
            ];
            menu.selected_profile = 0;
            menu.active_tab = super::MenuTab::Rally;
            menu.selected_rally_idx = 0;
            menu.season_tier = 1;
            menu.active_campaign = None;

            complete_stage(&mut menu, 60.0);
            let alice_r0_len = menu.active_campaign.as_ref().unwrap().itinerary.len();
            for _ in 1..alice_r0_len {
                complete_stage(&mut menu, 60.0);
            }
            let alice_done = menu.active_campaign.as_ref().unwrap();
            assert!(alice_done.rally_finished);
            assert_eq!(alice_done.player_name, "Entry34 Alice");
            assert_eq!(alice_done.championship_points.get("Entry34 Alice"), Some(&10));
            let alice_p2_ai = alice_done
                .standings
                .iter()
                .find(|s| !s.is_player && !s.retired && s.championship_points == 8)
                .expect("expected P2 AI with 8 points in Alice's Canberra")
                .driver_name
                .clone();

            // Switch active profile to Bob via the real Controls tab profile selector (row 13).
            menu.active_tab = super::MenuTab::Controls;
            menu.selected_control_row = 13;
            let _ = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
            assert_eq!(menu.active_profile_name(), "Entry34 Bob");

            // Return to Rally tab and advance to England SS1 as Bob -> zero carryover from Alice!
            menu.active_tab = super::MenuTab::Rally;
            complete_stage(&mut menu, 60.0);
            let bob_r1 = menu.active_campaign.as_ref().unwrap();
            assert_eq!(bob_r1.rally_index, 1);
            assert_eq!(bob_r1.player_name, "Entry34 Bob");
            assert!(
                !bob_r1.championship_points.contains_key("Entry34 Alice"),
                "Bob's campaign must not contain Alice's points map entry"
            );
            assert_eq!(
                bob_r1.championship_points.get("Entry34 Bob").copied().unwrap_or(0),
                0
            );
            assert_eq!(
                bob_r1.championship_points.get(&alice_p2_ai).copied().unwrap_or(0),
                0,
                "Bob's campaign must not inherit AI points from Alice's rally"
            );
            assert!(
                bob_r1.standings.iter().all(|s| s.championship_points == 0),
                "Bob's Rally 1 standings must start at 0 points for all drivers"
            );
            let saved_bob =
                rbr_gameplay::RallyCampaign::load_saved_points(&tmp_saves.join("campaign.ini"));
            assert!(!saved_bob.contains_key("Entry34 Alice"));
            assert_eq!(saved_bob.get("Entry34 Bob").copied().unwrap_or(0), 0);
            assert_eq!(
                saved_bob.get(&alice_p2_ai).copied().unwrap_or(0),
                0,
                "Bob's campaign.ini must not contain Alice's AI points"
            );

            // Failed next-rally launch transactional rollback:
            // Finish Canberra as "Retry Alice", inject an England load failure through
            // `apply_launch_drive_outcome(..., Err(...))`, switch active profile to "Retry Bob"
            // through Controls, and retry England successfully -> Bob MUST own England with 0
            // points and NO Alice/AI leakage! Also verify Alice retrying as Alice keeps her points.
            menu.profiles = vec![
                rbr_formats::profile::DriverProfile::new("Retry Alice"),
                rbr_formats::profile::DriverProfile::new("Retry Bob"),
            ];
            menu.selected_profile = 0;
            menu.active_tab = super::MenuTab::Rally;
            menu.selected_rally_idx = 0;
            menu.season_tier = 1;
            menu.active_campaign = None;

            complete_stage(&mut menu, 60.0);
            let r_alice_len = menu.active_campaign.as_ref().unwrap().itinerary.len();
            for _ in 1..r_alice_len {
                complete_stage(&mut menu, 60.0);
            }
            let retry_alice_done = menu.active_campaign.as_ref().unwrap();
            assert!(retry_alice_done.rally_finished);
            assert_eq!(retry_alice_done.player_name, "Retry Alice");
            assert_eq!(retry_alice_done.championship_points.get("Retry Alice"), Some(&10));
            let retry_ai = retry_alice_done
                .standings
                .iter()
                .find(|s| !s.is_player && !s.retired && s.championship_points == 8)
                .expect("expected P2 AI in Retry Alice Canberra")
                .driver_name
                .clone();

            // Trigger England launch as Alice, then fail the scene/rig load!
            let failed_cmd = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
            assert!(matches!(failed_cmd, super::MenuCommand::LaunchDrive { .. }));
            let mut results_dismissed = false;
            assert!(
                super::apply_launch_drive_outcome::<(), &str>(
                    &mut menu,
                    &mut results_dismissed,
                    Err("injected England load failure"),
                )
                .is_none()
            );
            // Prior finished Canberra campaign must remain untouched after failed load!
            {
                let retained = menu.active_campaign.as_ref().unwrap();
                assert_eq!(retained.rally_index, 0);
                assert!(retained.rally_finished);
                assert_eq!(retained.player_name, "Retry Alice");
                assert_eq!(menu.selected_rally_idx, 0);
            }

            // Switch to "Retry Bob" via real Controls tab (row 13) and retry England!
            menu.active_tab = super::MenuTab::Controls;
            menu.selected_control_row = 13;
            let _ = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
            assert_eq!(menu.active_profile_name(), "Retry Bob");

            menu.active_tab = super::MenuTab::Rally;
            let bob_retry_cmd = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
            let bob_stage_spec = match bob_retry_cmd {
                super::MenuCommand::LaunchDrive { stage_spec, .. } => stage_spec,
                other => panic!("expected LaunchDrive on Bob retry, got {other:?}"),
            };
            let (_, bob_tok) = super::apply_launch_drive_outcome::<(), &str>(
                &mut menu,
                &mut results_dismissed,
                Ok(()),
            )
            .expect("Bob retry launch must commit");
            menu.submit_finish(
                &bob_stage_spec,
                60.0,
                0.0,
                None,
                None,
                "XSARA",
                None,
                rbr_physics::VehicleDamageState::default(),
                None,
                bob_tok,
            );
            let bob_retry = menu.active_campaign.as_ref().unwrap();
            assert_eq!(
                bob_retry.player_name, "Retry Bob",
                "failed Alice launch must not pin Bob's retry to Alice's campaign"
            );
            assert_eq!(bob_retry.rally_index, 1);
            assert_eq!(bob_retry.current_stage_idx, 1);
            assert!(!bob_retry.championship_points.contains_key("Retry Alice"));
            assert_eq!(bob_retry.championship_points.get(&retry_ai).copied().unwrap_or(0), 0);
            let saved_retry =
                rbr_gameplay::RallyCampaign::load_saved_points(&tmp_saves.join("campaign.ini"));
            assert!(!saved_retry.contains_key("Retry Alice"));
            assert_eq!(saved_retry.get("Retry Bob").copied().unwrap_or(0), 0);
            assert_eq!(saved_retry.get(&retry_ai).copied().unwrap_or(0), 0);

            // Also verify same-owner retry after failed launch still preserves Alice's points!
            menu.selected_profile = 0; // Retry Alice
            menu.selected_rally_idx = 0;
            menu.active_campaign = None;
            complete_stage(&mut menu, 60.0);
            let a_len = menu.active_campaign.as_ref().unwrap().itinerary.len();
            for _ in 1..a_len {
                complete_stage(&mut menu, 60.0);
            }
            let fail2 = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
            assert!(matches!(fail2, super::MenuCommand::LaunchDrive { .. }));
            assert!(
                super::apply_launch_drive_outcome::<(), &str>(
                    &mut menu,
                    &mut results_dismissed,
                    Err("transient load failure"),
                )
                .is_none()
            );
            complete_stage(&mut menu, 60.0);
            let alice_retry = menu.active_campaign.as_ref().unwrap();
            assert_eq!(alice_retry.player_name, "Retry Alice");
            assert_eq!(alice_retry.rally_index, 1);
            assert_eq!(alice_retry.championship_points.get("Retry Alice"), Some(&10));
            assert_eq!(alice_retry.championship_points.get(&retry_ai), Some(&8));
        }

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    // -------------------------------------------------------------------------
    // Batch 1 (s5/rbr-viewer) discriminating regression tests
    // -------------------------------------------------------------------------

    fn sample_replay_frame() -> rbr_formats::replay::ReplayFrame {
        rbr_formats::replay::ReplayFrame {
            time_s: 0.0,
            car_origin_phys: [0.0, 0.0, 1.0],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
            speed_kmh: 0.0,
            engine_rpm: 1000.0,
            gear_idx: 2,
            surface_id: 0,
            flags: 0,
            throttle: 0.0,
            brake: 0.0,
            steer: 0.0,
            handbrake: 0.0,
            wheel_steer: [0.0; 4],
            wheel_spin: [0.0; 4],
            wheel_jounce: [0.0; 4],
        }
    }

    #[test]
    fn batch1_1_menu_launch_sanitizes_startup_cli_overrides_and_sets_tv_cam() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() || !root.join("Maps/track-88_M.col").is_file()
        {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b1_cli_sanitize_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        let _ = std::fs::create_dir_all(&tmp_saves);

        // Startup CLI poisoned with stage, car, physics, setup_path, tyre, weather, condition, record_replay.
        let mut poisoned_cli = test_cli_args(root.clone());
        poisoned_cli.stage = Some("Maps/track-10_O".to_string());
        poisoned_cli.car = Some("Cars/124_Abarth_RGT/124_Abarth_RGT.sgc".to_string());
        poisoned_cli.physics = Some("nonexistent_physics_override".to_string());
        poisoned_cli.setup_path = Some(tmp_saves.join("nonexistent_setup.lsp"));
        poisoned_cli.tyre = Some(rbr_render::TyreKind::Snow);
        poisoned_cli.weather = Some(rbr_formats::ini::WeatherPresetKind::HeavyRain);
        poisoned_cli.condition = "wet".to_string();
        poisoned_cli.condition_explicit = true;
        poisoned_cli.wet_water_override = Some(true);
        poisoned_cli.record_replay = Some(tmp_saves.join("leaked.rbrrpl"));
        poisoned_cli.tv_cam = false;

        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), poisoned_cli, None, None);

        // 1. LaunchDrive must ignore poisoned startup physics/setup/weather/record_replay and load track-41_O + XSARA dry.
        app.menu.prepare_launch_mode(super::ActiveRunMode::SingleStage);
        app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "Maps/track-41_O".to_string(),
            car_sgc: "Cars/XSARA/XSARA.sgc".to_string(),
            condition: "dry".to_string(),
            wet_water_override: None,
            countdown: false,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        let rig = app.rig.as_ref().expect("sanitized LaunchDrive must succeed");
        assert_eq!(rig.stage_spec, "Maps/track-41_O");
        assert_eq!(rig.car_sgc, "Cars/XSARA/XSARA.sgc");
        assert_eq!(rig.weather_preset.kind, rbr_formats::ini::WeatherPresetKind::Clear);
        assert!(rig.record_out_path.is_none(), "startup --record-replay must not leak into menu launches");

        // 2. LaunchReplay must ignore poisoned cli.stage/cli.car and enable TracksideTv camera.
        let rec_path = tmp_saves.join("replays/stage88.rbrrpl");
        let rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-88_M".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 1.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![sample_replay_frame()],
        };
        rec.save_to_file(&rec_path).expect("save test replay");
        app.execute_menu_command_headless(super::MenuCommand::LaunchReplay {
            replay_path: rec_path,
        });
        let rrig = app.replay_rig.as_ref().expect("sanitized LaunchReplay must succeed");
        assert_eq!(rrig.stage_name, "track-88_M");
        assert_eq!(rrig.cam_mode, super::DriveCameraMode::TracksideTv);
        assert_eq!(
            rrig.player.recording.header.car_path.to_ascii_lowercase(),
            "cars/xsara/xsara.sgc"
        );

        // 3. LaunchReplayRecording must ignore poisoned cli.stage/cli.car/cli.condition and enable TV cam.
        let rec2 = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 1.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![sample_replay_frame()],
        };
        app.execute_menu_command_headless(super::MenuCommand::LaunchReplayRecording {
            recording: Box::new(rec2),
            label: "ghost".to_string(),
        });
        let rrig2 = app
            .replay_rig
            .as_ref()
            .expect("sanitized LaunchReplayRecording must succeed");
        assert_eq!(rrig2.stage_name, "track-41_O");
        assert_eq!(rrig2.cam_mode, super::DriveCameraMode::TracksideTv);

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch1_2_replays_ghost_uses_file_stage_and_pb_gho_saves_real_ids_before_refresh() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-88_M.col").is_file() || !root.join("Cars/Cars.ini").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b1_replays_pb_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        // Part A: Disk-file [G] ghost launch in [6] REPLAYS uses file's own stage, not Tab 1 cursor.
        let stage_b_rpl = tmp_saves.join("replays/stage_b_custom.rbrrpl");
        let rec_b = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-88_M".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 42.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![sample_replay_frame()],
        };
        rec_b.save_to_file(&stage_b_rpl).expect("save Stage B replay");

        let mut menu = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-10_O"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            false,
            true,
        );
        assert_ne!(
            menu.current_stage().unwrap().spec,
            "Maps/track-88_M",
            "Tab 1 cursor must point at a different Stage A"
        );
        menu.active_tab = super::MenuTab::Replays;
        menu.refresh_replay_browser();
        let file_idx = menu
            .replay_items
            .iter()
            .position(|it| matches!(&it.source, crate::menu::ReplayBrowserSource::File(p) if p == &stage_b_rpl))
            .expect("Stage B replay must appear in browser");
        menu.selected_replay_row = file_idx;
        let cmd = menu.handle_key(winit::keyboard::KeyCode::KeyG, false);
        match cmd {
            super::MenuCommand::LaunchDrive {
                stage_spec,
                ghost_replay,
                ..
            } => {
                assert_eq!(stage_spec, "Maps/track-88_M");
                assert_eq!(ghost_replay.as_deref(), Some(stage_b_rpl.as_path()));
            }
            other => panic!("expected LaunchDrive for ghost race, got {other:?}"),
        }

        // Part B+C: PB finish on Maps/track-88_M in XSARA writes real stage_id=88, car_slot=0
        // BEFORE submit_finish/refresh_replay_browser() so Tab 6 immediately lists the PB.
        let mut cli = test_cli_args(root.clone());
        cli.stage = Some("Maps/track-88_M".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build rig for track-88_M");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);
        app.rig.as_mut().unwrap().session.race_time_s = 33.25;
        let _ = app.rig.as_mut().unwrap().session.finish_now();
        app.update_frame(1.0 / 60.0);

        let pb_rpl = app.menu.replay_path_for_stage("Maps/track-88_M");
        let pb_gho = pb_rpl.with_extension("gho");
        assert!(pb_rpl.is_file(), "PB .rbrrpl must be written");
        assert!(pb_gho.is_file(), "PB .gho must be written for classic stage 88");
        let parsed_gho =
            rbr_formats::replay::GhoGhostFile::parse(&std::fs::read(&pb_gho).unwrap())
                .expect("parse saved PB .gho");
        assert_eq!(parsed_gho.stage_id, 88, "PB .gho must encode real stage_id=88");
        assert_eq!(parsed_gho.car_slot, 0, "PB .gho must encode XSARA car_slot=0");
        assert_eq!(
            app.menu
                .records
                .get("Maps/track-88_M")
                .and_then(|r| r.replay_path.as_deref()),
            Some(pb_rpl.to_string_lossy().as_ref())
        );
        assert!(
            app.menu.replay_items.iter().any(|it| matches!(
                &it.source,
                crate::menu::ReplayBrowserSource::File(p) if p == &pb_rpl
            )),
            "menu.replay_items must immediately include the newly written PB without switching tabs"
        );

        // Part D: BTB / stage_id == 0 must NOT emit a broken .gho file.
        if let Some(rig) = app.rig.as_mut() {
            rig.stage_spec = "RX_CONTENT/Tracks/SyntheticBTB".to_string();
            rig.pb_submitted = false;
            rig.session.reset();
            rig.session.race_time_s = 40.0;
            let _ = rig.session.finish_now();
        }
        app.update_frame(1.0 / 60.0);
        let btb_rpl = app.menu.replay_path_for_stage("RX_CONTENT/Tracks/SyntheticBTB");
        assert!(btb_rpl.is_file(), "BTB PB .rbrrpl must still be written");
        assert!(
            !btb_rpl.with_extension("gho").exists(),
            "stage_id == 0 BTB PB must skip emitting broken .gho"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch1_3_garage_and_controls_respect_can_resume_and_toggle_ffb_invert() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b1_can_resume_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut menu = super::LauncherMenu::new(&root, tmp_saves.clone(), None, None, "dry", false, true);

        // Garage Enter with can_resume == false must keep menu open and return None.
        menu.active_tab = super::MenuTab::Garage;
        let cmd_g_no = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(menu.open, "Garage Enter must not close menu when can_resume == false");
        assert!(matches!(cmd_g_no, super::MenuCommand::None));

        // Garage Enter with can_resume == true closes and returns CloseResume (never ApplyLiveSetup).
        let cmd_g_yes = menu.handle_key(winit::keyboard::KeyCode::Enter, true);
        assert!(!menu.open);
        assert!(matches!(cmd_g_yes, super::MenuCommand::CloseResume));

        // Controls row 9 (INVERT FFB POLARITY) toggles on Space/Enter without closing menu.
        menu.open = true;
        menu.active_tab = super::MenuTab::Controls;
        menu.selected_control_row = 9;
        let before_inv = menu.ffb_settings.invert;
        let _ = menu.handle_key(winit::keyboard::KeyCode::Space, false);
        assert_eq!(menu.ffb_settings.invert, !before_inv);
        assert!(menu.open, "Space on Controls row 9 must stay open when can_resume == false");
        let _ = menu.handle_key(winit::keyboard::KeyCode::Enter, true);
        assert_eq!(menu.ffb_settings.invert, before_inv);
        assert!(menu.open, "Enter on Controls row 9 must toggle checkbox rather than closing menu");

        // Controls row 0 Enter/Space respects can_resume.
        menu.selected_control_row = 0;
        let _ = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(menu.open, "Controls row 0 Enter must stay open when can_resume == false");
        let _ = menu.handle_key(winit::keyboard::KeyCode::Space, false);
        assert!(menu.open, "Controls row 0 Space must stay open when can_resume == false");
        let _ = menu.handle_key(winit::keyboard::KeyCode::Enter, true);
        assert!(!menu.open, "Controls row 0 Enter should close when can_resume == true");

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch1_4_garage_enter_and_rally_school_protect_authored_setup() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-88_M.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b1_school_setup_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let cli = test_cli_args(root.clone());
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);
        app.menu.open = true;
        app.menu.active_tab = super::MenuTab::School;
        let a9_idx = app
            .menu
            .school
            .lessons
            .iter()
            .position(|l| l.code == "A9")
            .expect("lesson A9 exists");
        app.menu.selected_lesson = a9_idx;
        let launch_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(launch_cmd, super::MenuCommand::LaunchDrive { .. }));
        app.execute_menu_command_headless(launch_cmd);

        let rig = app.rig.as_ref().expect("A9 rig loaded");
        let authored_spring = rig.sim.config.wheels[0].spring_stiffness;
        assert_eq!(
            app.menu.active_run_mode,
            super::ActiveRunMode::RallySchool { lesson_idx: a9_idx }
        );

        // Open menu -> visit [4] GARAGE (loads stock d_gravel.lsp) -> Enter -> must preserve sfgravel.lsp!
        app.menu.open = true;
        let _ = app.menu.handle_key(winit::keyboard::KeyCode::Digit4, true);
        assert_eq!(app.menu.active_tab, super::MenuTab::Garage);
        let stock_garage_doc = app.menu.setup_doc.clone();
        let enter_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, true);
        assert!(matches!(enter_cmd, super::MenuCommand::CloseResume));
        app.execute_menu_command_headless(enter_cmd);
        assert!(
            (app.rig.as_ref().unwrap().sim.config.wheels[0].spring_stiffness - authored_spring).abs()
                < 1e-3,
            "visiting Garage and pressing Enter must not clobber authored school setup"
        );

        // Direct ApplyLiveSetup during RallySchool must also be rejected.
        let mut mutated = stock_garage_doc;
        mutated.corners[0].spring_stiffness = authored_spring + 15_000.0;
        mutated.corners[1].spring_stiffness = authored_spring + 15_000.0;
        app.execute_menu_command_headless(super::MenuCommand::ApplyLiveSetup {
            setup: Box::new(mutated),
        });
        assert!(
            (app.rig.as_ref().unwrap().sim.config.wheels[0].spring_stiffness - authored_spring).abs()
                < 1e-3,
            "ApplyLiveSetup must be rejected while ActiveRunMode::RallySchool is active"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch1_5_failed_school_and_duplicate_campaign_gate_pb_and_surface_results() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b1_results_gate_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut menu = super::LauncherMenu::new(&root, tmp_saves.clone(), None, None, "dry", false, true);
        let b3_idx = menu
            .school
            .lessons
            .iter()
            .position(|l| l.code == "B3")
            .expect("lesson B3 exists");
        // Seed prior Gold medal on B3, then finish with a retail speed violation (82 km/h).
        menu.school.lessons[b3_idx].medal = rbr_gameplay::SchoolMedal::Gold;
        menu.active_run_mode = super::ActiveRunMode::RallySchool { lesson_idx: b3_idx };
        let completed_before = menu.active_profile().unwrap().stages_completed;

        let (is_pb, note) = menu.submit_finish(
            "Maps/track-83_M",
            18.5,
            0.0,
            None,
            None,
            "XSARA",
            None,
            rbr_physics::VehicleDamageState::default(),
            Some(Err("EXCEEDED 80 KM/H SPEED CAP (82 KM/H)".to_string())),
            None,
        );
        assert!(!is_pb, "failed Rally School run must never record a PB");
        assert!(menu.records.get("Maps/track-83_M").is_none());
        assert_eq!(
            menu.active_profile().unwrap().stages_completed,
            completed_before,
            "failed Rally School run must not increment stages_completed"
        );
        assert!(note.as_deref().is_some_and(|n| n.contains("FAILED")));

        let res = rbr_gameplay::StageResult {
            raw_time_s: 18.5,
            penalties_s: 0.0,
            total_time_s: 18.5,
            split1_s: None,
            split2_s: None,
            max_speed_kmh: 82.0,
            false_start: false,
            resets_count: 0,
            impact_count: 0,
            tyres_changed: 0,
            fidelity_mode: super::FidelityMode::AuthenticNgp75,
            practice_tainted: false,
        };
        let overlay =
            menu.build_post_stage_results(&res, "Maps/track-83_M", "BASIC LESSON 3", None);
        assert!(
            overlay
                .standings_rows
                .iter()
                .any(|(k, v, _)| k == "ATTEMPT RESULT" && v == "FAILED"),
            "failed school attempt must display FAILED instead of prior GOLD: {:?}",
            overlay.standings_rows
        );
        assert!(
            !overlay
                .standings_rows
                .iter()
                .any(|(k, v, _)| k.contains("AWARDED") && v == "GOLD")
        );
        assert!(
            overlay
                .bulletins
                .iter()
                .any(|b| b.contains("EXCEEDED 80 KM/H")),
            "school failure reason must be visible in PostStageResultsOverlay bulletins: {:?}",
            overlay.bulletins
        );

        // Campaign duplicate finish (`attempt_token = None`) must not increment stages_completed,
        // must not overwrite PB with a faster duplicate time, and must surface ALREADY RECORDED.
        menu.active_tab = super::MenuTab::Rally;
        let cmd = menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        let stage_spec = match cmd {
            super::MenuCommand::LaunchDrive { stage_spec, .. } => stage_spec,
            other => panic!("expected Rally LaunchDrive, got {other:?}"),
        };
        let tok = menu.commit_launched_drive();
        let (pb1, _) = menu.submit_finish(
            &stage_spec,
            120.0,
            0.0,
            None,
            None,
            "XSARA",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            tok,
        );
        assert!(pb1);
        let stages_after_first = menu.active_profile().unwrap().stages_completed;

        let (pb_dup, _) = menu.submit_finish(
            &stage_spec,
            90.0,
            0.0,
            None,
            None,
            "XSARA",
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            None,
        );
        assert!(!pb_dup, "duplicate Campaign attempt must not overwrite PB");
        assert_eq!(
            menu.active_profile().unwrap().stages_completed,
            stages_after_first,
            "duplicate Campaign attempt must not increment stages_completed"
        );
        assert!((menu.records.get(&stage_spec).unwrap().best_time_s - 120.0).abs() < 1e-4);
        let dup_overlay = menu.build_post_stage_results(&res, &stage_spec, "SS1", None);
        assert!(
            dup_overlay
                .bulletins
                .iter()
                .any(|b| b.contains("STAGE ALREADY RECORDED")),
            "duplicate notice must surface inside PostStageResultsOverlay bulletins: {:?}",
            dup_overlay.bulletins
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch1_9_and_10_rebind_guards_and_rebound_held_keys_take_precedence() {
        use rbr_formats::profile::BindAction;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b1_rebind_held_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut cli = test_cli_args(root.clone());
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build rig");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);

        // 1. Rebind capture must ignore OS key-repeat Enter and reject reserved Tab/SuperLeft.
        app.menu.open = true;
        app.menu.active_tab = super::MenuTab::Controls;
        app.menu.selected_control_row = super::CONTROL_KEYBIND_ROW_START; // Throttle
        app.handle_key_input_headless(
            winit::keyboard::KeyCode::Enter,
            winit::event::ElementState::Pressed,
            false,
        );
        assert_eq!(app.menu.awaiting_rebind, Some(BindAction::Throttle));
        // Repeated Enter must NOT self-capture!
        app.handle_key_input_headless(
            winit::keyboard::KeyCode::Enter,
            winit::event::ElementState::Pressed,
            true,
        );
        assert_eq!(app.menu.awaiting_rebind, Some(BindAction::Throttle));
        assert_eq!(app.menu.bindings.get(BindAction::Throttle), "KeyW");

        // Reserved Tab and SuperLeft must be rejected while keeping awaiting_rebind active.
        for bad in [winit::keyboard::KeyCode::Tab, winit::keyboard::KeyCode::SuperLeft] {
            app.handle_key_input_headless(bad, winit::event::ElementState::Pressed, false);
            assert_eq!(app.menu.awaiting_rebind, Some(BindAction::Throttle));
            assert_eq!(app.menu.bindings.get(BindAction::Throttle), "KeyW");
        }

        // Backslash is newly supported and completes rebind cleanly.
        app.handle_key_input_headless(
            winit::keyboard::KeyCode::Backslash,
            winit::event::ElementState::Pressed,
            false,
        );
        assert_eq!(app.menu.awaiting_rebind, None);
        assert_eq!(app.menu.bindings.get(BindAction::Throttle), "Backslash");

        // 2. Rebound held driving keys (KeyI, KeyK, Digit1, ArrowUp) must enter keys_down and
        //    never be hijacked by hardcoded hotkeys or Digit1..4 camera presets.
        let mut b = rbr_formats::profile::ControlBindings::default();
        b.set(BindAction::Throttle, "KeyI");
        b.set(BindAction::Brake, "KeyK");
        b.set(BindAction::Handbrake, "Digit1");
        b.set(BindAction::Clutch, "ArrowUp");
        app.input_mgr.set_bindings(b);
        app.menu.open = false;

        let orig_mirror = app.rig.as_ref().unwrap().virtual_mirror_enabled;
        let orig_manual_clutch = app.rig.as_ref().unwrap().manual_clutch;
        let sentinel_eye = glam::Vec3::new(123.0, 45.0, -67.0);
        app.camera.eye = sentinel_eye;

        for code in [
            winit::keyboard::KeyCode::KeyI,
            winit::keyboard::KeyCode::KeyK,
            winit::keyboard::KeyCode::Digit1,
            winit::keyboard::KeyCode::ArrowUp,
        ] {
            app.handle_key_input_headless(code, winit::event::ElementState::Pressed, false);
        }
        assert_eq!(
            app.rig.as_ref().unwrap().virtual_mirror_enabled,
            orig_mirror,
            "Throttle=KeyI must not toggle virtual mirror"
        );
        assert_eq!(
            app.rig.as_ref().unwrap().manual_clutch,
            orig_manual_clutch,
            "Brake=KeyK must not toggle manual clutch"
        );
        assert_eq!(
            app.camera.eye, sentinel_eye,
            "Handbrake=Digit1 must not reset camera to Start preset"
        );
        let (inp, _, _) = app.input_mgr.poll(&app.keys_down, true, true, true, 0.0, 1.0 / 60.0);
        assert_eq!(inp.throttle, 1.0);
        assert_eq!(inp.brake, 1.0);
        assert_eq!(inp.handbrake, 1.0);
        assert_eq!(inp.clutch, 1.0);

        // Releasing KeyI while still holding ArrowUp must keep Clutch=1 and drop Throttle to 0.
        app.handle_key_input_headless(
            winit::keyboard::KeyCode::KeyI,
            winit::event::ElementState::Released,
            false,
        );
        let (inp2, _, _) = app.input_mgr.poll(&app.keys_down, true, true, true, 0.0, 1.0 / 60.0);
        assert_eq!(inp2.throttle, 0.0);
        assert_eq!(inp2.clutch, 1.0);

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch1_11_surface_lifecycle_handles_zero_resize_clamp_and_surface_errors() {
        let mut lc = super::SurfaceLifecycle::new(1280, 720);
        assert!(!lc.should_render(), "unconfigured surface must not render");

        // Non-zero resize clamps to max_texture_dimension_2d.
        assert_eq!(
            lc.on_resize(10_000, 4_000, 8192),
            super::SurfaceLifecycleAction::Configure {
                width: 8192,
                height: 4000
            }
        );
        assert!(lc.should_render());

        // Minimized 0x0 suspends cleanly without configuring 1x1.
        assert_eq!(lc.on_resize(0, 0, 8192), super::SurfaceLifecycleAction::Suspend);
        assert!(!lc.should_render());

        // Restore to normal dimensions resumes rendering.
        assert_eq!(
            lc.on_resize(1920, 1080, 8192),
            super::SurfaceLifecycleAction::Configure {
                width: 1920,
                height: 1080
            }
        );
        assert!(lc.should_render());

        // Suboptimal frame renders and requests post-present reconfigure.
        assert_eq!(
            lc.on_surface_result(Ok(true), 1920, 1080, 8192),
            super::SurfaceAcquireOutcome::Render {
                reconfigure_after_present: true
            }
        );

        // Lost / Outdated refresh dimensions from window.inner_size().
        assert_eq!(
            lc.on_surface_result(Err(&wgpu::SurfaceError::Lost), 1600, 900, 8192),
            super::SurfaceAcquireOutcome::Reconfigure {
                width: 1600,
                height: 900
            }
        );
        assert_eq!(
            lc.on_surface_result(Err(&wgpu::SurfaceError::Outdated), 0, 0, 8192),
            super::SurfaceAcquireOutcome::Suspend
        );
        assert!(!lc.should_render());

        // Timeout / Other skip without exiting.
        let _ = lc.on_resize(1280, 720, 8192);
        assert_eq!(
            lc.on_surface_result(Err(&wgpu::SurfaceError::Timeout), 1280, 720, 8192),
            super::SurfaceAcquireOutcome::SkipFrame
        );
        assert!(lc.should_render());

        // OutOfMemory transitions cleanly to ExitApp.
        assert_eq!(
            lc.on_surface_result(Err(&wgpu::SurfaceError::OutOfMemory), 1280, 720, 8192),
            super::SurfaceAcquireOutcome::ExitApp
        );
        assert!(!lc.should_render());
    }

    #[test]
    fn batch1_12_call_for_help_copy_is_dynamic_across_modes_and_rebinds() {
        use rbr_formats::profile::BindAction;
        use rbr_gameplay::OutsideAssistanceRule;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b1_cfh_copy_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut cli = test_cli_args(root.clone());
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build rig");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);
        app.pause_menu_open = true;

        let mut bindings = rbr_formats::profile::ControlBindings::default();
        bindings.set(BindAction::CallForHelp, "KeyG");
        app.input_mgr.set_bindings(bindings);

        for (rule, expected_pen) in [
            (OutsideAssistanceRule::DamageOffOrSafe, "+10S"),
            (OutsideAssistanceRule::SeasonTier(1), "+10S"),
            (OutsideAssistanceRule::SeasonTier(2), "+20S"),
            (OutsideAssistanceRule::SeasonTier(3), "+35S"),
        ] {
            app.rig
                .as_mut()
                .unwrap()
                .session
                .set_outside_assistance_rule(rule);
            let pause = app.build_pause_overlay().expect("pause overlay");
            assert_eq!(pause.items[2], format!("CALL FOR HELP ({expected_pen})"));
            assert!(!pause.items[2].contains("+5S"));

            let hud = super::build_hud_state(
                app.rig.as_ref().unwrap(),
                None,
                None,
                None,
                app.input_mgr.bindings(),
            );
            let prompt = rbr_render::format_off_track_cfh_prompt(
                &hud.call_for_help_key_label,
                hud.call_for_help_penalty_s,
            );
            assert_eq!(
                prompt,
                format!("OFF TRACK - PRESS [G] CALL FOR HELP ({expected_pen})")
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch1_13_resolve_car_sgc_for_slot_uses_cars_ini_and_fixes_all_8_slots() {
        use rbr_formats::catalog::GameCatalog;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if root.join("Cars/Cars.ini").is_file() {
            let cat = GameCatalog::scan(&root);
            let expected = [
                (0u32, "cars/xsara/xsara.sgc"),
                (1, "cars/accent/accent.sgc"),
                (2, "cars/zr/zr.sgc"),
                (3, "cars/lancer_evo_vii/lancer_evo_vii.sgc"),
                (4, "cars/peugeot_206/peugeot_206.sgc"),
                (5, "cars/impreza03/impreza03.sgc"),
                (6, "cars/corolla/corolla.sgc"),
                (7, "cars/impreza00/impreza00.sgc"),
            ];
            for (slot, exp_low) in expected {
                let got = super::resolve_car_sgc_for_slot(&root, &cat, slot);
                assert_eq!(
                    got.to_ascii_lowercase(),
                    exp_low,
                    "slot {slot} must resolve to {exp_low} (got {got})"
                );
            }
        }

        // Synthetic custom Cars.ini overrides fallback order.
        let tmp_root = std::env::temp_dir().join(format!(
            "rbr_b1_cars_ini_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(tmp_root.join("Cars")).unwrap();
        std::fs::write(
            tmp_root.join("Cars/Cars.ini"),
            "[Car05]\nFileName = \"Cars\\CustomSub\\CustomSub.sgc\"\n",
        )
        .unwrap();
        let empty_cat = GameCatalog {
            stages: Vec::new(),
            cars: Vec::new(),
        };
        assert_eq!(
            super::resolve_car_sgc_for_slot(&tmp_root, &empty_cat, 5),
            "Cars/CustomSub/CustomSub.sgc"
        );

        // Fallback without Cars.ini must still avoid KitCar/EVO_II/IMPREZA00/124_Abarth collisions.
        let _ = std::fs::remove_file(tmp_root.join("Cars/Cars.ini"));
        let make_car = |folder: &str, sgc: &str| rbr_formats::catalog::CatalogCar {
            folder_name: folder.to_string(),
            display_name: folder.to_string(),
            sgc_rel_path: sgc.to_string(),
        };
        let tricky_cat = GameCatalog {
            stages: Vec::new(),
            cars: vec![
                make_car("124_Abarth_RGT", "Cars/124_Abarth_RGT/124_Abarth_RGT.sgc"),
                make_car("Citroen_Xsara_KitCar", "Cars/Citroen_Xsara_KitCar/Citroen_Xsara_KitCar.sgc"),
                make_car("IMPREZA00", "Cars/IMPREZA00/IMPREZA00.sgc"),
                make_car("IMPREZA03", "Cars/IMPREZA03/IMPREZA03.sgc"),
                make_car("LANCER_EVO_II", "Cars/LANCER_EVO_II/LANCER_EVO_II.sgc"),
                make_car("LANCER_EVO_VII", "Cars/LANCER_EVO_VII/LANCER_EVO_VII.sgc"),
                make_car("XSARA", "Cars/XSARA/XSARA.sgc"),
                make_car("ZR", "Cars/ZR/ZR.sgc"),
            ],
        };
        assert_eq!(super::resolve_car_sgc_for_slot(&tmp_root, &tricky_cat, 0), "Cars/XSARA/XSARA.sgc");
        assert_eq!(super::resolve_car_sgc_for_slot(&tmp_root, &tricky_cat, 2), "Cars/ZR/ZR.sgc");
        assert_eq!(
            super::resolve_car_sgc_for_slot(&tmp_root, &tricky_cat, 3),
            "Cars/LANCER_EVO_VII/LANCER_EVO_VII.sgc"
        );
        assert_eq!(
            super::resolve_car_sgc_for_slot(&tmp_root, &tricky_cat, 5),
            "Cars/IMPREZA03/IMPREZA03.sgc"
        );
        assert_eq!(
            super::resolve_car_sgc_for_slot(&tmp_root, &tricky_cat, 7),
            "Cars/IMPREZA00/IMPREZA00.sgc"
        );
        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn batch1_14_live_drive_clamps_dt_to_50ms_and_resets_last_frame_on_reload() {
        use rbr_physics::FIXED_DT;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b1_dt_clamp_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut cli = test_cli_args(root.clone());
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build rig");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);

        // Single 100 ms hitch frame must advance stage clock by <= 50 ms, locked to VehicleSim.
        app.update_frame(0.10);
        let rig = app.rig.as_ref().unwrap();
        assert!(
            rig.session.race_time_s <= 0.05 + FIXED_DT,
            "live drive_dt must clamp to 0.05 s, got race_time_s={}",
            rig.session.race_time_s
        );
        assert!(
            (rig.session.race_time_s as f64 - rig.sim.state.sim_time_s).abs()
                <= f64::from(FIXED_DT) * 1.5,
            "stage clock ({}) and physics clock ({}) must stay synchronized",
            rig.session.race_time_s,
            rig.sim.state.sim_time_s
        );

        // Blocking scene reload must reset last_frame so frame 1 does not absorb load latency.
        app.last_frame = std::time::Instant::now() - std::time::Duration::from_secs(3);
        app.reload_gpu_scene(rbr_render::SceneData::new());
        assert!(
            app.last_frame.elapsed() < std::time::Duration::from_millis(500),
            "reload_gpu_scene must reset self.last_frame"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch1_15_drive_test_rpl_records_real_car_slot_and_rejects_interactive_rpl() {
        use rbr_formats::replay::{RplControlFrame, RplInputRecorder, RplReplayFile};

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() || !root.join("Cars/Cars.ini").is_file() {
            return;
        }
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_b1_dl3_rpl_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        // 1. CLI validation rejects interactive `--record-replay *.rpl` cleanly.
        let mut interactive_rpl_cli = test_cli_args(root.clone());
        interactive_rpl_cli.record_replay = Some(tmp_dir.join("bad_interactive.rpl"));
        interactive_rpl_cli.drive_test_secs = None;
        let err = super::validate_cli_args(&interactive_rpl_cli)
            .expect_err("interactive --record-replay *.rpl must fail CLI validation");
        assert!(err.contains(".rbrrpl") && err.contains("--drive-test"));

        // Interactive `.rbrrpl` and `--drive-test *.rpl` are accepted.
        let mut interactive_rbrrpl = test_cli_args(root.clone());
        interactive_rbrrpl.record_replay = Some(tmp_dir.join("ok.rbrrpl"));
        assert!(super::validate_cli_args(&interactive_rbrrpl).is_ok());

        let mut dt_rpl_cli = test_cli_args(root.clone());
        dt_rpl_cli.drive_test_secs = Some(1.0);
        dt_rpl_cli.record_replay = Some(tmp_dir.join("ok_dt.rpl"));
        assert!(super::validate_cli_args(&dt_rpl_cli).is_ok());

        // Runtime interactive saver refuses writing pose bytes into `.rpl`.
        let dummy_rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/IMPREZA03/IMPREZA03.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 1.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![sample_replay_frame()],
        };
        let bad_path = tmp_dir.join("never_created.rpl");
        assert!(super::save_explicit_interactive_replay(&bad_path, &dummy_rec).is_err());
        assert!(!bad_path.exists());

        // 2. Drive-test .rpl recording with IMPREZA03 writes real Cars.ini car_slot == 5.
        let mut cli = test_cli_args(root.clone());
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/IMPREZA03/IMPREZA03.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build IMPREZA03 rig");
        let mut rig = rig.expect("rig present");
        let mut carried_dmg = rbr_physics::VehicleDamageState {
            radiator_damage: 0.42,
            aero_front_damage: 2,
            ..rbr_physics::VehicleDamageState::default()
        };
        carried_dmg.panel_detached[0] = true;
        rig.sim.set_stage_start_damage(carried_dmg);
        rig.session.split1_s = Some(19.25);
        rig.session.split2_s = Some(41.50);
        rig.session.race_time_s = 68.75;
        let mut rec = RplInputRecorder::new();
        rec.push_frame(
            RplControlFrame {
                throttle: 0.8,
                ..RplControlFrame::default()
            },
            rig.sim.state.car_origin_phys.into(),
        );
        let rpl = super::finalize_drive_test_rpl(&cli, &rig, rec);
        let parsed = RplReplayFile::parse(&rpl.encode_v8()).expect("parse v8 rpl");
        assert_eq!(parsed.car_slot, 5, "IMPREZA03 must record car_slot == 5, not 0");
        let snap = parsed
            .damage_snapshot
            .as_ref()
            .expect("exported v8 rpl must embed stage-start HGMD damage snapshot");
        assert!(!snap.is_pristine());
        assert!((snap.engine.radiator_damage - 0.42).abs() < 1e-5);
        assert_eq!(snap.mounted_panels[0], 2);
        assert!((parsed.replay_info[0] - 19.25).abs() < 1e-4);
        assert!((parsed.replay_info[1] - 41.50).abs() < 1e-4);
        assert!((parsed.replay_info[2] - 68.75).abs() < 1e-4);

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn batch1_16_resimulate_rpl_applies_wet_road_wetness_for_parity() {
        use rbr_formats::replay::{RplControlFrame, RplInputRecorder, RplReplayFile};

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let make_rpl = |wetness_mode: u32| -> RplReplayFile {
            let mut rec = RplInputRecorder::new();
            for i in 0..360 {
                let steer = if i >= 120 { 0.45 } else { 0.0 };
                rec.push_frame(
                    RplControlFrame {
                        throttle: 1.0,
                        steer,
                        ..RplControlFrame::default()
                    },
                    [0.0; 3],
                );
            }
            let mut rpl = rec.finish("HarwoodWetParity", 41, 0, 0, 0, 300, None);
            rpl.set_wetness_mode(wetness_mode);
            RplReplayFile::parse(&rpl.encode_v8()).expect("parse v8 rpl")
        };

        let mut cli = test_cli_args(root);
        cli.stage = None;
        cli.car = None;
        cli.condition_explicit = false;
        cli.weather = None;

        let dry_rpl = make_rpl(0);
        let wet_rpl = make_rpl(2);
        let dry_rec = super::resimulate_rpl_to_recording(&cli, &dry_rpl, "dry").expect("resim dry");
        let wet_rec = super::resimulate_rpl_to_recording(&cli, &wet_rpl, "wet").expect("resim wet");
        let dry_last = dry_rec.frames.last().expect("dry last frame");
        let wet_last = wet_rec.frames.last().expect("wet last frame");
        let disp = (glam::Vec3::from(dry_last.car_origin_phys)
            - glam::Vec3::from(wet_last.car_origin_phys))
        .length();
        assert!(
            disp > 0.05 || (dry_last.speed_kmh - wet_last.speed_kmh).abs() > 0.25,
            "wet .rpl resimulation must reflect wet road_wetness vs dry (disp={disp:.4}m, dry_v={:.2}, wet_v={:.2})",
            dry_last.speed_kmh,
            wet_last.speed_kmh
        );
    }

    #[test]
    fn batch2_1_hotseat_exit_and_campaign_owner_gating_and_profile_credit() {
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b2_6_6_owner_mode_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut menu = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-41_O"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            false,
            true,
        );
        // 1. Hotseat exit via [N] resets active_run_mode back to SingleStage so SingleStage results render.
        menu.active_tab = super::MenuTab::Rally;
        let _ = menu.handle_key(KeyCode::KeyH, false);
        let cmd = menu.handle_key(KeyCode::Enter, false);
        assert!(matches!(cmd, super::MenuCommand::LaunchDrive { .. }));
        let _ = menu.commit_launched_drive();
        assert_eq!(menu.active_run_mode, super::ActiveRunMode::Hotseat);
        let _ = menu.handle_key(KeyCode::KeyN, false);
        assert_eq!(menu.active_run_mode, super::ActiveRunMode::SingleStage);
        let sample_res = rbr_gameplay::StageResult {
            raw_time_s: 95.0,
            penalties_s: 0.0,
            total_time_s: 95.0,
            split1_s: Some(30.0),
            split2_s: Some(62.0),
            max_speed_kmh: 140.0,
            false_start: false,
            resets_count: 0,
            impact_count: 0,
            tyres_changed: 0,
            fidelity_mode: super::FidelityMode::AuthenticNgp75,
            practice_tainted: false,
        };
        let ss_overlay =
            menu.build_post_stage_results(&sample_res, "Maps/track-41_O", "HARWOOD", None);
        assert!(
            ss_overlay.title.contains("TIMING SHEET") && !ss_overlay.title.contains("HOTSEAT"),
            "after exiting Hotseat, post-stage results must render SingleStage sheet, got '{}'",
            ss_overlay.title
        );

        // 2. Alice enters an unfinished campaign & Service Park, then switches active profile to Bob.
        menu.selected_profile = 0;
        menu.profiles[0].name = "ALICE".to_string();
        menu.profiles.push(rbr_formats::profile::DriverProfile {
            name: "BOB".to_string(),
            ..rbr_formats::profile::DriverProfile::default()
        });
        menu.active_tab = super::MenuTab::Rally;
        let dmg = rbr_physics::VehicleDamageState {
            radiator_damage: 0.4,
            ..rbr_physics::VehicleDamageState::default()
        };
        for _ in 0..4 {
            let cmd = menu.handle_key(KeyCode::Enter, false);
            let camp_stage = match cmd {
                super::MenuCommand::LaunchDrive { stage_spec, .. } => stage_spec,
                other => panic!("expected Rally LaunchDrive, got {other:?}"),
            };
            let tok = menu.commit_launched_drive();
            let _ = menu.submit_finish_for_context(
                &camp_stage,
                120.0,
                0.0,
                None,
                None,
                "XSARA",
                Some("Cars/XSARA/XSARA.sgc"),
                Some("ALICE"),
                None,
                dmg,
                None,
                tok,
                false,
            );
            if menu.in_service_park() {
                break;
            }
        }
        assert!(
            menu.in_service_park(),
            "Alice should enter Service Park during Rally 0 leg break"
        );
        let alice_stages_before = menu.profiles[0].stages_completed;
        let bob_stages_before = menu.profiles[1].stages_completed;

        // Switch active profile to Bob while Alice's unfinished campaign/Service Park is open.
        menu.selected_profile = 1;
        assert!(
            !menu.in_service_park(),
            "Bob must NOT see Alice's unfinished Service Park"
        );
        let bob_toggle = menu.handle_key(KeyCode::Space, false);
        assert!(matches!(bob_toggle, super::MenuCommand::None));
        let bob_enter = menu.handle_key(KeyCode::Enter, false);
        assert!(
            matches!(bob_enter, super::MenuCommand::None),
            "Bob must be blocked from committing/launching Alice's unfinished campaign/Service Park"
        );
        assert!(
            menu.status_message
                .as_deref()
                .is_some_and(|s| s.contains("ALICE")),
            "status message should explain Alice owns the unfinished campaign: {:?}",
            menu.status_message
        );

        // Finishing an in-flight Alice rig while Bob is active credits Alice's stages_completed.
        menu.active_run_mode = super::ActiveRunMode::SingleStage;
        let _ = menu.submit_finish_for_context(
            "Maps/track-41_O",
            98.0,
            0.0,
            None,
            None,
            "XSARA",
            Some("Cars/XSARA/XSARA.sgc"),
            Some("ALICE"),
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            None,
            false,
        );
        assert_eq!(menu.profiles[0].stages_completed, alice_stages_before + 1);
        assert_eq!(menu.profiles[1].stages_completed, bob_stages_before);

        // 3. Empty season.rallies + finished active_campaign must return MenuCommand::None on Enter.
        menu.selected_profile = 0;
        if let Some(camp) = menu.active_campaign.as_mut() {
            camp.rally_finished = true;
            camp.active_service_park = None;
        }
        menu.season.rallies.clear();
        let empty_cmd = menu.handle_key(KeyCode::Enter, false);
        assert!(
            matches!(empty_cmd, super::MenuCommand::None),
            "empty season.rallies + finished campaign must not relaunch finished rally: {empty_cmd:?}"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch2_2_post_stage_results_and_repair_tree_use_driven_stage_and_car() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() || !root.join("Maps/track-40_O.col").is_file()
        {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b2_6_7_driven_context_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        // Tab 1 cursor points to track-41_O + XSARA.
        let mut menu = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-41_O"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            false,
            true,
        );
        menu.active_run_mode = super::ActiveRunMode::SingleStage;

        // Record a distinct PB on track-40_O (115.00 s = 01:55.00) while Tab 1 sits on track-41_O.
        let _ = menu.submit_finish_for_context(
            "Maps/track-40_O",
            115.0,
            0.0,
            None,
            None,
            "IMPREZA03",
            Some("Cars/IMPREZA03/IMPREZA03.sgc"),
            None,
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            None,
            false,
        );
        let res = rbr_gameplay::StageResult {
            raw_time_s: 120.0,
            penalties_s: 0.0,
            total_time_s: 120.0,
            split1_s: None,
            split2_s: None,
            max_speed_kmh: 130.0,
            false_start: false,
            resets_count: 0,
            impact_count: 0,
            tyres_changed: 0,
            fidelity_mode: super::FidelityMode::AuthenticNgp75,
            practice_tainted: false,
        };
        let overlay = menu.build_post_stage_results(&res, "Maps/track-40_O", "TRACK 40", None);
        assert!(
            overlay
                .standings_rows
                .iter()
                .any(|(k, v, _)| k.contains("PERSONAL BEST") && v == "01:55.00"),
            "build_post_stage_results must use driven stage_spec (track-40_O PB 01:55.00), not Tab 1 cursor: {:?}",
            overlay.standings_rows
        );

        // Repair tree lookup uses explicitly passed driven car_sgc (IMPREZA03), not Tab 1 XSARA.
        let tree = menu.load_repair_tree_for_car("Cars/IMPREZA03/IMPREZA03.sgc");
        assert!(
            tree.is_some(),
            "load_repair_tree_for_car must load driven IMPREZA03 repair tree independently of Tab 1 cursor"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch2_3_stage_spec_for_id_never_falls_back_to_unrelated_current_stage() {
        let tmp_root = std::env::temp_dir().join(format!(
            "rbr_b2_6_8_stage_id_{}",
            std::process::id()
        ));
        let tmp_saves = tmp_root.join("saves");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(tmp_root.join("RX_CONTENT/Tracks/CustomBtbStage")).unwrap();
        std::fs::write(
            tmp_root.join("RX_CONTENT/Tracks/CustomBtbStage/track.ini"),
            "[track]\nname=CustomBtbStage\n",
        )
        .unwrap();

        let mut menu = super::LauncherMenu::new(
            &tmp_root,
            tmp_saves,
            None,
            None,
            "dry",
            false,
            true,
        );
        // Seed an unrelated stage as the sole catalog entry so `current_stage()` is Some(...).
        menu.catalog.stages = vec![rbr_formats::catalog::CatalogStage {
            spec: "RX_CONTENT/Tracks/CustomBtbStage".to_string(),
            display_name: "CustomBtbStage".to_string(),
            kind: rbr_formats::catalog::StageFormatKind::BtbRx,
            surface_hint: "Gravel".to_string(),
            length_km: 1.0,
        }];
        menu.selected_stage = 0;

        assert_eq!(
            menu.stage_spec_for_id(81),
            "Maps/track-81_M",
            "missing school stage 81 must resolve Maps/track-81_M, never BTB current_stage()"
        );
        assert_eq!(
            menu.stage_spec_for_id(41),
            "Maps/track-41_O",
            "missing classic stage 41 must resolve Maps/track-41_O, never BTB current_stage()"
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn batch2_4_failed_launch_restores_menu_audio_when_idle() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b2_6_10_menu_audio_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut cli = test_cli_args(root.clone());
        cli.no_audio = false;
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);
        assert!(app.rig.is_none() && app.replay_rig.is_none() && app.menu_audio.is_none());

        app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "Maps/nonexistent_stage_99999".to_string(),
            car_sgc: "Cars/XSARA/XSARA.sgc".to_string(),
            condition: "dry".to_string(),
            wet_water_override: None,
            countdown: false,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        assert!(app.menu.open);
        assert!(
            app.menu_audio.is_some(),
            "failed LaunchDrive while idle must restore frontend menu_audio"
        );

        app.menu_audio = None;
        app.execute_menu_command_headless(super::MenuCommand::LaunchReplay {
            replay_path: tmp_saves.join("missing_replay.rbrrpl"),
        });
        assert!(app.menu.open);
        assert!(
            app.menu_audio.is_some(),
            "failed LaunchReplay while idle must restore frontend menu_audio"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch2_5_mouse_click_clears_status_and_pause_choice_4_selects_single_stage() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b2_6_11_status_pause_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let cli = test_cli_args(root.clone());
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);
        app.menu.open = true;
        app.menu.status_message = Some("STALE ERROR BANNER".to_string());

        // Click tab bar (tab 1 is around x=260, y=85 in 1280x720: tab_y=72..100).
        let (_cmd, hit) = app.menu.handle_mouse_click((1280, 720), 260.0, 85.0, false);
        assert!(hit, "click on launcher tab must register as hit");
        assert!(
            app.menu.status_message.is_none(),
            "non-None menu mouse click must clear stale status_message"
        );

        // Pause choice PAUSE_IDX_CONTROLS (4) -> Controls tab; then PAUSE_IDX_LAUNCHER (5) -> Stage & Car Launcher must reset to SingleStage.
        assert!(!app.activate_pause_menu_choice_headless(super::PAUSE_IDX_CONTROLS));
        assert_eq!(app.menu.active_tab, super::MenuTab::Controls);
        app.menu.open = false;
        assert!(!app.activate_pause_menu_choice_headless(super::PAUSE_IDX_LAUNCHER));
        assert!(app.menu.open);
        assert_eq!(
            app.menu.active_tab,
            super::MenuTab::SingleStage,
            "Pause choice PAUSE_IDX_LAUNCHER ('Stage & Car Launcher') must always switch to MenuTab::SingleStage"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch2_6_and_8_ffb_deadzone_threshold_and_input_filter_baseline_and_reset() {
        use winit::keyboard::KeyCode;

        let tmp_root = std::env::temp_dir().join(format!(
            "rbr_b2_7_6_7_8_controls_{}",
            std::process::id()
        ));
        let tmp_saves = tmp_root.join("saves");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_saves).unwrap();
        std::fs::write(
            tmp_root.join("PC_InputFilter.ini"),
            "[STEER::BUTTON_DIGITAL]\nActive = 1\nRiseRate = 3.2\nFallRate = 4.5\nMaxSpeedFade = 0.35\nMaxSpeedFadeSpeed = 42.0\n",
        )
        .unwrap();
        std::fs::write(
            tmp_saves.join("controls.ini"),
            "[Filter]\nkb_rise_rate = 4.0\n\n[FFB]\ngain = NaN\ndeadzone = 0.05\n",
        )
        .unwrap();

        let mut menu =
            super::LauncherMenu::new(&tmp_root, tmp_saves.clone(), None, None, "dry", false, true);
        // 1. PC_InputFilter.ini baseline preserved; NaN gain rejected; deadzone_threshold defaulted.
        assert!(
            (menu.input_filter.steer_digital.max_speed_fade_speed - 42.0).abs() < 1e-4,
            "load_saved_controls must inherit PC_InputFilter.ini baseline (got {})",
            menu.input_filter.steer_digital.max_speed_fade_speed
        );
        assert!((menu.input_filter.steer_digital.rise_rate - 4.0).abs() < 1e-4);
        assert!(
            menu.ffb_settings.gain.is_finite() && menu.ffb_settings.gain > 0.0,
            "NaN gain in controls.ini must be rejected"
        );
        assert!(
            menu.ffb_settings.deadzone > 0.0 && menu.ffb_settings.deadzone_threshold > 0.0,
            "legacy controls.ini with deadzone > 0 must enable deadzone_threshold"
        );
        // NGP.dll!0x100646b0 deadzone actually suppresses small center torque inside deadzone!
        let (_, small_di) = menu.ffb_settings.shape_output(
            0.04,
            1.0,
            rbr_physics::SurfaceType::Tarmac,
            0.02,
        );
        assert_eq!(
            small_di, 0,
            "small torque inside FFB center deadzone must be zeroed"
        );
        let (_, big_di) = menu.ffb_settings.shape_output(
            0.50,
            1.0,
            rbr_physics::SurfaceType::Tarmac,
            0.02,
        );
        assert_ne!(
            big_di, 0,
            "large torque above deadzone_threshold must pass through"
        );

        // 2. Controls row 8 adjusts deadzone & deadzone_threshold and persists round-trip on [F].
        menu.active_tab = super::MenuTab::Controls;
        menu.selected_control_row = 8;
        let _ = menu.handle_key(KeyCode::ArrowRight, false);
        assert!(menu.ffb_settings.deadzone >= 0.059);
        assert!(menu.ffb_settings.deadzone_threshold > 0.0);
        let _ = menu.handle_key(KeyCode::KeyF, false);
        let reloaded =
            super::LauncherMenu::new(&tmp_root, tmp_saves.clone(), None, None, "dry", false, true);
        assert!((reloaded.ffb_settings.deadzone - menu.ffb_settings.deadzone).abs() < 1e-3);
        assert!(
            (reloaded.ffb_settings.deadzone_threshold - menu.ffb_settings.deadzone_threshold).abs()
                < 1e-3
        );

        // 3. Controls [R] reset reloads PC_InputFilter.ini baseline and persists controls.ini on disk.
        let _ = menu.handle_key(KeyCode::KeyR, false);
        assert!((menu.input_filter.steer_digital.max_speed_fade_speed - 42.0).abs() < 1e-4);
        assert!((menu.input_filter.steer_digital.rise_rate - 3.2).abs() < 1e-4);
        let after_reset =
            super::LauncherMenu::new(&tmp_root, tmp_saves.clone(), None, None, "dry", false, true);
        assert!(
            (after_reset.input_filter.steer_digital.rise_rate
                - menu.input_filter.steer_digital.rise_rate)
                .abs()
                < 1e-3,
            "[R] reset must persist reset filter settings to controls.ini"
        );
        assert!(
            (after_reset.ffb_settings.deadzone - 0.0).abs() < 1e-4,
            "[R] reset must persist reset FFB deadzone to controls.ini"
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn batch2_9_replay_speed_keys_escape_to_menu_and_replay_hud_parity() {
        use winit::event::ElementState;
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b2_7_10_rh6_replay_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut frame = sample_replay_frame();
        frame.surface_id = 3; // Real shipped material ID
        let rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 10.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![frame, {
                let mut f2 = frame;
                f2.time_s = 10.0;
                f2
            }],
        };

        let mut cli = test_cli_args(root.clone());
        cli.weather = Some(rbr_formats::ini::WeatherPresetKind::HeavyRain);
        cli.night_dusk = 0.70;
        cli.no_audio = true;
        let (scene, mut rrig) =
            super::build_replay_scene_from_recording(&cli, rec, "test_replay", "dry")
                .expect("build replay scene");
        assert!(
            scene.atmosphere.precipitation_intensity > 0.3,
            "replay scene must apply --weather HeavyRain atmosphere"
        );
        assert!((scene.atmosphere.night_dusk_factor - 0.70).abs() < 1e-4);
        assert!(rrig.headlights_on, "HeavyRain + night_dusk must enable replay headlights");

        // Real driveline distance + real surface label + OFF/MUTE audio status in build_replay_hud_state.
        let total_len = rrig.driveline.total_length_m();
        assert!(total_len > 500.0);
        rrig.tv_driveline_proj = Some(rbr_gameplay::DrivelineProjection {
            distance_m: 123.4,
            lateral_offset_m: 0.0,
            nearest_point: glam::Vec3::ZERO,
            forward_tangent: glam::Vec3::Y,
            segment_index: 0,
            segment_t: 0.0,
        });
        rrig.audio_muted = false;
        rrig.audio = None;
        let pose = rrig.player.sample_at(0.0).expect("pose");
        let hud = super::build_replay_hud_state(&rrig, &pose);
        assert!((hud.distance_driven_m - 123.4).abs() < 1e-2);
        assert!((hud.distance_remaining_m - (total_len - 123.4)).abs() < 1e-1);
        assert_ne!(
            hud.surface_name, "REPLAY",
            "replay HUD must report real surface material name instead of hardcoded REPLAY"
        );
        assert_eq!(hud.audio_label, "OFF");
        assert!(hud.warnings.headlights);
        rrig.audio_muted = true;
        assert_eq!(super::build_replay_hud_state(&rrig, &pose).audio_label, "MUTE");

        // Speed stepping (+/- across [0.25, 0.5, 1.0, 2.0, 4.0]) and Escape opening menu instead of exiting.
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, Some(rrig));
        assert!((app.replay_rig.as_ref().unwrap().player.speed_scale - 1.0).abs() < 1e-4);
        assert!(!app.handle_key_input_headless(KeyCode::Equal, ElementState::Pressed, false));
        assert!((app.replay_rig.as_ref().unwrap().player.speed_scale - 2.0).abs() < 1e-4);
        assert!(!app.handle_key_input_headless(KeyCode::NumpadAdd, ElementState::Pressed, false));
        assert!((app.replay_rig.as_ref().unwrap().player.speed_scale - 4.0).abs() < 1e-4);
        assert!(!app.handle_key_input_headless(KeyCode::Minus, ElementState::Pressed, false));
        assert!((app.replay_rig.as_ref().unwrap().player.speed_scale - 2.0).abs() < 1e-4);
        assert!(!app.handle_key_input_headless(KeyCode::NumpadSubtract, ElementState::Pressed, false));
        assert!((app.replay_rig.as_ref().unwrap().player.speed_scale - 1.0).abs() < 1e-4);
        assert!(!app.handle_key_input_headless(KeyCode::Minus, ElementState::Pressed, false));
        assert!((app.replay_rig.as_ref().unwrap().player.speed_scale - 0.5).abs() < 1e-4);
        assert!(!app.handle_key_input_headless(KeyCode::Minus, ElementState::Pressed, false));
        assert!((app.replay_rig.as_ref().unwrap().player.speed_scale - 0.25).abs() < 1e-4);

        let should_exit =
            app.handle_key_input_headless(KeyCode::Escape, ElementState::Pressed, false);
        assert!(!should_exit, "Escape in replay must open launcher menu, not quit");
        assert!(app.menu.open);

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch2_11_chase_and_hero_camera_snaps_across_teleports_and_nan_reset() {
        let start_pos = glam::Vec3::new(0.0, 1.0, 0.0);
        let far_pos = glam::Vec3::new(0.0, 1.0, 500.0);
        let cfh_pos = glam::Vec3::new(0.0, 1.0, 20.0);
        let fwd = glam::Vec3::Z;

        for mode in [super::DriveCameraMode::Chase, super::DriveCameraMode::TracksideHero] {
            // 1. 500 m teleport (restart / replay wrap) snaps immediately on frame 1.
            let mut prev_eye = start_pos - fwd * 6.4 + glam::Vec3::Y * 2.15;
            let mut prev_target = start_pos + fwd * 4.8 + glam::Vec3::Y * 0.85;
            let mut expected_eye = glam::Vec3::NAN;
            let mut expected_target = glam::Vec3::NAN;
            let expected = super::compute_chase_camera_from_pose(
                glam::Mat4::from_translation(far_pos),
                far_pos,
                fwd,
                None,
                0.0,
                16.0 / 9.0,
                mode,
                &mut expected_eye,
                &mut expected_target,
                1.0 / 60.0,
            );
            let snapped = super::compute_chase_camera_from_pose(
                glam::Mat4::from_translation(far_pos),
                far_pos,
                fwd,
                None,
                0.0,
                16.0 / 9.0,
                mode,
                &mut prev_eye,
                &mut prev_target,
                1.0 / 60.0,
            );
            assert!(
                snapped.eye.distance(expected.eye) < 0.5,
                "{mode:?} must snap across 500 m teleport (dist={:.2}m)",
                snapped.eye.distance(expected.eye)
            );

            // 2. Explicit NaN reset (e.g. 20 m CFH / camera cycle) snaps immediately on frame 1.
            let mut nan_eye = glam::Vec3::NAN;
            let mut nan_target = glam::Vec3::NAN;
            let cfh_cam = super::compute_chase_camera_from_pose(
                glam::Mat4::from_translation(cfh_pos),
                cfh_pos,
                fwd,
                None,
                0.0,
                16.0 / 9.0,
                mode,
                &mut nan_eye,
                &mut nan_target,
                1.0 / 60.0,
            );
            assert!(cfh_cam.eye.is_finite() && cfh_cam.eye.distance(cfh_pos) < 12.0);
        }
    }

    #[test]
    fn batch2_14_and_15_digidash_1280_engine_destroyed_alert_weather_lights_and_precip() {
        use winit::event::ElementState;
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_b2_rh7_8_9_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        // 1. RH-7: --width 640/800/1024 all load canonical 1280 digidash layout (vis_rev_max ~368x278).
        for w in [640u32, 800, 1024] {
            let mut cli = test_cli_args(root.clone());
            cli.width = w;
            cli.height = 480;
            cli.stage = Some("Maps/track-41_O".to_string());
            cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
            cli.drive = true;
            let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build rig");
            let rig = rig.expect("rig");
            let vis_rev_max_x = rig
                .digidash_layout
                .rev_led_pos
                .iter()
                .filter(|p| p[0] < 450 && p[1] < 450)
                .map(|p| p[0])
                .max()
                .unwrap_or(0);
            let vis_rev_max_y = rig
                .digidash_layout
                .rev_led_pos
                .iter()
                .filter(|p| p[0] < 450 && p[1] < 450)
                .map(|p| p[1])
                .max()
                .unwrap_or(0);
            assert!(
                vis_rev_max_x >= 300 && vis_rev_max_y >= 220,
                "width={w} must use canonical 1280 digidash canvas, got ({vis_rev_max_x}, {vis_rev_max_y})"
            );
        }

        // 2. RH-8: Destroyed engine shows ENGINE DESTROYED - CANNOT RESTART, never starter prompt.
        let mut cli = test_cli_args(root.clone());
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.weather = Some(rbr_formats::ini::WeatherPresetKind::Clear);
        let (mut scene, rig) = super::build_scene_and_rig(&cli, None).expect("build rig");
        let mut rig = rig.expect("rig");
        rig.sim.state.damage.engine_health = 0.05;
        rig.sim.state.stalled = true;
        rig.sim.state.hydrolocked = false;
        let hud = super::build_hud_state(
            &rig,
            None,
            None,
            None,
            &rbr_formats::profile::ControlBindings::default(),
        );
        assert_eq!(
            hud.mechanical_alert.as_deref(),
            Some("ENGINE DESTROYED - CANNOT RESTART")
        );

        // 3. RH-9: KeyB storm auto-headlights turn on in HeavyFog/HeavyRain and turn off back in Clear.
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, Some(rig), None);
        assert!(!app.rig.as_ref().unwrap().sim.state.headlights_on);
        // Clear -> PartlyCloudy -> Overcast -> LightFog -> HeavyFog (4 presses)
        for _ in 0..4 {
            app.handle_key_input_headless(KeyCode::KeyB, ElementState::Pressed, false);
        }
        assert_eq!(
            app.rig.as_ref().unwrap().weather_preset.kind,
            rbr_formats::ini::WeatherPresetKind::HeavyFog
        );
        assert!(
            app.rig.as_ref().unwrap().sim.state.headlights_on,
            "KeyB entering HeavyFog must enable storm auto-headlights"
        );
        // HeavyFog -> LightRain -> HeavyRain -> LightSnow -> HeavySnow -> Clear (5 presses)
        for _ in 0..5 {
            app.handle_key_input_headless(KeyCode::KeyB, ElementState::Pressed, false);
        }
        assert_eq!(
            app.rig.as_ref().unwrap().weather_preset.kind,
            rbr_formats::ini::WeatherPresetKind::Clear
        );
        assert!(
            !app.rig.as_ref().unwrap().sim.state.headlights_on,
            "KeyB leaving storm weather in daylight must turn auto-weather headlights back off"
        );

        // 4. RH-9: Precipitation & windscreen advance in headless HeavyRain renderer.
        let heavy_rain = rbr_formats::ini::TrackWeatherPreset::default_for(
            rbr_formats::ini::WeatherPresetKind::HeavyRain,
            0.95,
        );
        scene.atmosphere = rbr_render::Atmosphere::from_weather_preset(&heavy_rain);
        let mut renderer = rbr_render::Renderer::new_headless(&scene).expect("headless renderer");
        let cam = rbr_render::Camera::from_preset(rbr_render::CameraPreset::Chase, scene.start_pose);
        for _ in 0..10 {
            renderer.update_precipitation(1.0 / 60.0, glam::Vec3::new(0.0, 0.0, 20.0));
            renderer.update_windscreen(
                1.0 / 60.0,
                rbr_render::WindscreenOverlayInput {
                    visible: true,
                    precip_intensity: heavy_rain.precipitation_intensity,
                    is_snow: false,
                    speed_mps: 20.0,
                    water_depth_m: 0.0,
                    wiper_angle_rad: 0.0,
                    wipers_active: false,
                    crack_damage: 0.0,
                },
            );
        }
        let _ = renderer
            .render_to_rgba8(320, 180, &cam)
            .expect("render precip frame");
        assert!(
            renderer.active_precip_count() > 0 && renderer.windscreen_drop_count() > 0,
            "HeavyRain headless steps must produce active precipitation ({}) and windscreen drops ({})",
            renderer.active_precip_count(),
            renderer.windscreen_drop_count()
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn batch2_16_dl5_dl6_dl7_dl8_ghost_car_tyre_normalization_start_pose_and_restart_order() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-10_O.col").is_file()
            || !root.join("Maps/track-41_O.trk").is_file()
            || !root.join("Cars/Cars.ini").is_file()
        {
            return;
        }
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_b2_dl5_8_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(tmp_dir.join("Maps")).unwrap();

        // 1. DL-5: Ghost resolver picks slot-5 IMPREZA03 + Gravel tyre even when player chose XSARA.
        let (gcar, gtyre) = super::resolve_ghost_car_and_tyre(
            &root,
            "car-slot-5",
            "slot-5",
            "Cars/XSARA/XSARA.sgc",
            None,
            rbr_physics::StageSurface::Gravel,
        );
        assert!(
            gcar.eq_ignore_ascii_case("Cars/IMPREZA03/IMPREZA03.sgc"),
            "slot-5 ghost must resolve IMPREZA03 mesh, got '{gcar}'"
        );
        assert_eq!(gtyre, rbr_render::TyreKind::Gravel);

        // 2. DL-6: `--car xsara` normalizes to canonical `.sgc`, slot 0, replay identity round-trip,
        //    and `--tyre snow` on tarmac stage applies snow physics TyreCompound.
        let norm = super::normalize_car_spec(&root, "xsara");
        assert!(
            norm.eq_ignore_ascii_case("Cars/XSARA/XSARA.sgc"),
            "normalize_car_spec('xsara') must return canonical .sgc, got '{norm}'"
        );
        assert_eq!(super::resolve_car_slot_from_cars_ini(&root, &norm), Some(0));
        let (rpl_car, rpl_slot, _) =
            super::resolve_replay_audio_identity(&root, Some("xsara"), "car-slot-5", "slot-5");
        assert!(rpl_car.eq_ignore_ascii_case("Cars/XSARA/XSARA.sgc"));
        assert_eq!(rpl_slot, Some(0));

        let mut snow_cli = test_cli_args(root.clone());
        snow_cli.stage = Some("Maps/track-10_O".to_string()); // Tarmac stage
        snow_cli.car = Some("xsara".to_string());
        snow_cli.tyre = Some(rbr_render::TyreKind::Snow);
        snow_cli.drive = true;
        snow_cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&snow_cli, None).expect("build tarmac+snow");
        let rig = rig.expect("rig");
        assert!(rig.car_sgc.eq_ignore_ascii_case("Cars/XSARA/XSARA.sgc"));
        assert_eq!(
            rig.sim.config.surface,
            rbr_physics::StageSurface::Snow,
            "--tyre snow must apply Snow physics surface/compound even on tarmac stage"
        );
        assert!(!rig.driveline_phys.is_empty());

        // 3. DL-7: Synthetic stage without LBS `start_location` (`.trk` driveline + `.dls` `start_m`):
        //    `resolve_rpl_stage_start_pose` matches `render_to_phys(load_stage.start_pose)`.
        let synth_base = tmp_dir.join("Maps/track-999_O");
        // Write minimal valid LBS chunk (hdr=8, type=9, id=9, size=4) with NO start_location and NO driveline.
        let mut min_lbs = Vec::new();
        min_lbs.extend_from_slice(&8u32.to_le_bytes());
        min_lbs.extend_from_slice(&9u32.to_le_bytes());
        min_lbs.extend_from_slice(&9u32.to_le_bytes());
        min_lbs.extend_from_slice(&4u32.to_le_bytes());
        min_lbs.extend_from_slice(b"test");
        std::fs::write(synth_base.with_extension("lbs"), &min_lbs).unwrap();
        std::fs::copy(
            root.join("Maps/track-41_O.trk"),
            synth_base.with_extension("trk"),
        )
        .unwrap();
        std::fs::copy(
            root.join("Maps/track-41_O.dls"),
            synth_base.with_extension("dls"),
        )
        .unwrap();
        let stage_scene = rbr_render::load_stage(
            &tmp_dir,
            &rbr_render::StageLoadOptions::new("Maps/track-999_O"),
        )
        .expect("load synthetic trk+dls stage");
        let (rpl_pos, rpl_fwd) = super::resolve_rpl_stage_start_pose(&synth_base);
        let expected_pos = rbr_physics::render_to_phys(stage_scene.start_pose.position);
        let expected_fwd = rbr_physics::render_to_phys(stage_scene.start_pose.forward);
        assert!(
            rpl_pos.distance(expected_pos) < 1e-3 && rpl_fwd.distance(expected_fwd) < 1e-3,
            "resolve_rpl_stage_start_pose ({rpl_pos:?}) must match stage_loader compute_start_pose ({expected_pos:?})"
        );
        let sess = rbr_gameplay::StageSession::load_for_stage(
            &tmp_dir,
            &synth_base,
            expected_pos,
            true,
        );
        assert!(
            !sess.driveline.samples().is_empty(),
            ".trk-only stage must populate session.driveline / driveline_phys"
        );

        // 4. DL-8: `pad_actions.restart` ignores pre-restart throttle; `toggle_auto_shift` updates
        //    same-tick `inputs.auto_shift`; CFH from gear 5 emits no phantom `GearChanged`.
        let tmp_saves = tmp_dir.join("saves");
        let mut app = make_headless_viewer_app(&root, tmp_saves, snow_cli, Some(rig), None);
        // Step forward briefly so sim_time_s > 0.
        app.step_live_drive_frame(
            1.0 / 60.0,
            rbr_physics::CarInputs {
                throttle: 1.0,
                auto_shift: true,
                ..rbr_physics::CarInputs::default()
            },
            crate::input::PadActions::default(),
            true,
        );
        assert!(app.rig.as_ref().unwrap().sim.state.sim_time_s > 0.0);

        // Trigger pad restart while throttle == 1.0 -> reset tick must NOT step physics or apply throttle.
        app.step_live_drive_frame(
            1.0 / 60.0,
            rbr_physics::CarInputs {
                throttle: 1.0,
                auto_shift: true,
                ..rbr_physics::CarInputs::default()
            },
            crate::input::PadActions {
                restart: true,
                toggle_auto_shift: true,
                ..crate::input::PadActions::default()
            },
            true,
        );
        {
            let r = app.rig.as_ref().unwrap();
            assert_eq!(
                r.sim.state.sim_time_s, 0.0,
                "pad restart tick must not step physics with stale pre-restart inputs"
            );
            assert_eq!(r.last_inputs.throttle, 0.0);
            assert!(
                !r.auto_shift && !r.last_inputs.auto_shift,
                "toggle_auto_shift must update same-tick inputs.auto_shift"
            );
        }

        // Shift into 5th gear (gear_idx = 6), move off-track, call CFH -> next update emits NO GearChanged!
        {
            let r = app.rig.as_mut().unwrap();
            r.sim.select_gear(6);
            r.sim.state.gear_idx = 6;
            r.prev_gear_idx = 6;
            r.session.sync_gear_baseline(6);
            // Put car off-track so CFH triggers cleanly.
            r.session.projection.lateral_offset_m = 40.0;
        }
        app.trigger_call_for_help();
        {
            let r = app.rig.as_mut().unwrap();
            assert_eq!(r.gear_shift_timer_s, 0.0);
            assert_eq!(r.prev_gear_idx, r.sim.state.gear_idx);
            let next_events = r.session.update(
                &r.sim.state,
                &rbr_physics::CarInputs::default(),
                1.0 / 60.0,
            );
            assert!(
                !next_events
                    .iter()
                    .any(|e| matches!(e, rbr_gameplay::StageEvent::GearChanged { .. })),
                "CFH reset must NOT emit phantom GearChanged event: {next_events:?}"
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn cleanup_fast_s5v1_menu_garage_profile_conditions_paths_and_pacenote_reload() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_cleanup_s5v1_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        // 1. Item 6: replay_path_for_stage is collision-safe across punctuation/case differences.
        let mut menu_only = super::LauncherMenu::new(
            &tmp_dir,
            tmp_dir.join("saves"),
            None,
            None,
            "dry",
            true,
            true,
        );
        let p_dash = menu_only.replay_path_for_stage("Maps/track-1");
        let p_under = menu_only.replay_path_for_stage("Maps/track_1");
        let p_dot = menu_only.replay_path_for_stage("BTB/stage.a");
        let p_hyp = menu_only.replay_path_for_stage("BTB/stage-a");
        assert_ne!(p_dash, p_under, "punctuation-differing stage specs must not collide");
        assert_ne!(p_dot, p_hyp, "dot vs hyphen stage specs must not collide");

        // 2. Item 8: resolve_stage_base normalizes backslashes and guards Maps/ prefix.
        let win_base = super::resolve_stage_base(&tmp_dir, r"Maps\missing_stage");
        assert_eq!(
            win_base,
            tmp_dir.join("Maps/missing_stage"),
            "Maps\\ prefix must normalize without doubling Maps/Maps/"
        );
        let mat_only = tmp_dir.join("custom_mat_stage.mat");
        std::fs::write(&mat_only, b"").unwrap();
        assert_eq!(
            super::resolve_stage_base(&tmp_dir, "custom_mat_stage"),
            tmp_dir.join("custom_mat_stage"),
            ".mat-only stage must resolve directly"
        );

        // 3. Item 4: out-of-bounds condition_idx never panics across helper, overlay, or keys.
        menu_only.condition_idx = 999;
        assert_eq!(menu_only.current_condition(), "dry");
        let ov = menu_only.to_overlay_state();
        assert_eq!(ov.condition_label, "DRY");

        // 4. Item 3: profile switch with uninstalled voice_pack / pacenote_style falls back to 0.
        menu_only.voice_packs = vec![
            rbr_formats::pacenote::VoicePackInfo {
                id: "english/male/steve".to_string(),
                label: "Steve (EN)".to_string(),
                dir: tmp_dir.join("steve"),
                clip_count: 100,
            },
            rbr_formats::pacenote::VoicePackInfo {
                id: "french/male/jean".to_string(),
                label: "Jean (FR)".to_string(),
                dir: tmp_dir.join("jean"),
                clip_count: 100,
            },
        ];
        menu_only.pacenote_styles = vec!["Numeric".to_string(), "Descriptive".to_string()];
        let prof_a = rbr_formats::profile::DriverProfile {
            name: "Alpha".to_string(),
            voice_pack: "french/male/jean".to_string(),
            pacenote_style: "Descriptive".to_string(),
            ..Default::default()
        };
        let prof_b = rbr_formats::profile::DriverProfile {
            name: "Beta".to_string(),
            voice_pack: "nonexistent/voice/pack".to_string(),
            pacenote_style: "NonexistentStyle".to_string(),
            ..Default::default()
        };
        menu_only.profiles = vec![prof_a, prof_b];
        menu_only.selected_profile = 0;
        menu_only.selected_voice_pack = 1;
        menu_only.selected_style = 1;
        menu_only.active_tab = rbr_render::MenuTab::Controls;
        menu_only.selected_control_row = 13; // CAREER PROFILE
        let _ = menu_only.handle_key(winit::keyboard::KeyCode::ArrowRight, false);
        assert_eq!(menu_only.selected_profile, 1);
        assert_eq!(
            menu_only.selected_voice_pack, 0,
            "uninstalled profile voice_pack must fall back to index 0"
        );
        assert_eq!(
            menu_only.selected_style, 0,
            "uninstalled profile pacenote_style must fall back to index 0"
        );

        // 5. Item 5: empty car catalog reports "NO CARS AVAILABLE" on Rally, Hotseat, and School Enter.
        menu_only.catalog.cars.clear();
        menu_only.active_tab = rbr_render::MenuTab::Rally;
        let _ = menu_only.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert_eq!(menu_only.status_message.as_deref(), Some("NO CARS AVAILABLE"));

        menu_only.active_hotseat = Some(rbr_gameplay::HotseatSession::new_hotseat(
            "Maps/track-41_O".to_string(),
            "Loch Ard".to_string(),
            "dry".to_string(),
            vec!["P1".to_string(), "P2".to_string()],
        ));
        let _ = menu_only.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert_eq!(menu_only.status_message.as_deref(), Some("NO CARS AVAILABLE"));
        menu_only.active_hotseat = None;

        menu_only.active_tab = rbr_render::MenuTab::School;
        let _ = menu_only.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert_eq!(menu_only.status_message.as_deref(), Some("NO CARS AVAILABLE"));

        if root.is_dir() {
            // 6. Item 1 & Item 7: ApplyLiveSetup preserves name & tyre_compound_idx;
            //    ApplyLiveControls skips PaceNoteCatalog disk reload when voice/style unchanged.
            let saves = tmp_dir.join("game_saves");
            let mut cli = test_cli_args(root.clone());
            cli.stage = Some("Maps/track-41_O".to_string());
            cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
            cli.drive = true;
            cli.no_countdown = true;
            let (_scene, rig) = super::build_scene_and_rig(
                &cli,
                Some(("english/male/steve", "Numeric", 2.5)),
            )
            .expect("build rig with pacenote opts");
            let mut app = make_headless_viewer_app(&root, saves, cli, rig, None);
            // Select matching stage/car in menu so selected_setup_identity() matches active rig.
            app.menu.selected_stage = app
                .menu
                .catalog
                .stages
                .iter()
                .position(|s| s.spec.eq_ignore_ascii_case("Maps/track-41_O"))
                .unwrap_or(0);
            app.menu.selected_car = app
                .menu
                .catalog
                .cars
                .iter()
                .position(|c| c.sgc_rel_path.eq_ignore_ascii_case("Cars/XSARA/XSARA.sgc"))
                .unwrap_or(0);
            assert!(app.menu.reload_setup_for_selected_car());

            // Item 1: ApplyLiveSetup with custom name + tyre_compound_idx preserves both.
            let mut custom_setup = app.menu.setup_doc.clone();
            custom_setup.name = "MyCustomGravelSetup".to_string();
            custom_setup.tyre_compound_idx = 2;
            app.execute_menu_command_headless(super::MenuCommand::ApplyLiveSetup {
                setup: Box::new(custom_setup),
            });
            assert_eq!(app.menu.setup_doc.name, "MyCustomGravelSetup");
            assert_eq!(app.menu.setup_doc.tyre_compound_idx, 2);

            // Item 7: FFB slider nudge with same voice_pack & style does NOT reload catalog.
            assert_eq!(app.rig.as_ref().unwrap().pacenote_catalog_reloads, 0);
            app.execute_menu_command_headless(super::MenuCommand::ApplyLiveControls {
                filter: app.menu.input_filter,
                ffb: rbr_physics::FfbSettings {
                    gain: 1.15,
                    ..app.menu.ffb_settings
                },
                bindings: Box::new(app.menu.bindings.clone()),
                voice_pack: "english/male/steve".to_string(),
                pacenote_style: "Numeric".to_string(),
                pacenote_lead_s: 3.0,
                fidelity_mode: super::FidelityMode::AuthenticNgp75,
                hud_config: app.menu.hud_config,
            });
            assert_eq!(
                app.rig.as_ref().unwrap().pacenote_catalog_reloads,
                0,
                "FFB/filter/lead nudge without voice/style change must skip disk catalog reload"
            );
            assert!((app.rig.as_ref().unwrap().sim.ffb_settings.gain - 1.15).abs() < 1e-5);

            // Changing pacenote_style DOES reload PaceNoteCatalog once.
            app.execute_menu_command_headless(super::MenuCommand::ApplyLiveControls {
                filter: app.menu.input_filter,
                ffb: app.menu.ffb_settings,
                bindings: Box::new(app.menu.bindings.clone()),
                voice_pack: "english/male/steve".to_string(),
                pacenote_style: "Descriptive".to_string(),
                pacenote_lead_s: 3.0,
                fidelity_mode: super::FidelityMode::AuthenticNgp75,
                hud_config: app.menu.hud_config,
            });
            assert_eq!(
                app.rig.as_ref().unwrap().pacenote_catalog_reloads,
                1,
                "changing pacenote_style must trigger PaceNoteCatalog reload"
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn cleanup_fast_s5v2_mouse_wheel_retina_drag_steer_reset_bindings_and_ux() {
        use winit::dpi::PhysicalPosition;
        use winit::event::{ElementState, MouseScrollDelta};
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_cleanup_s5v2_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        // 1. Item 14(a): menu_key_ui_sfx suppresses cursor/confirm/back SFX during awaiting_rebind.
        for key in [
            KeyCode::ArrowUp,
            KeyCode::ArrowDown,
            KeyCode::KeyW,
            KeyCode::Space,
            KeyCode::Enter,
            KeyCode::Escape,
            KeyCode::Digit1,
        ] {
            assert!(
                super::menu_key_ui_sfx(key, true).is_none(),
                "awaiting_rebind must suppress UI SFX for {key:?}"
            );
            assert!(
                super::menu_key_ui_sfx(key, false).is_some(),
                "normal menu navigation must keep UI SFX for {key:?}"
            );
        }

        let base_root = if root.is_dir() { root.clone() } else { tmp_dir.clone() };
        let cli = test_cli_args(base_root.clone());
        let mut app = make_headless_viewer_app(&base_root, tmp_dir.join("saves"), cli, None, None);

        // 2. Item 9: MouseWheel scrolls Controls tab (28 rows) cleanly via LineDelta and PixelDelta.
        app.menu.open = true;
        app.menu.active_tab = rbr_render::MenuTab::Controls;
        app.menu.selected_control_row = 0;
        assert!(app.handle_mouse_wheel_headless(MouseScrollDelta::LineDelta(0.0, -3.0), 1.0));
        assert_eq!(app.menu.selected_control_row, 3);
        // PixelDelta scaled by 2x Retina: 48 px at 2x = 1 row down (negative y scrolls down).
        assert!(app.handle_mouse_wheel_headless(
            MouseScrollDelta::PixelDelta(PhysicalPosition::new(0.0, -48.0)),
            2.0
        ));
        assert_eq!(app.menu.selected_control_row, 4);
        // Scroll all the way down to row 27 (28-row Controls tab) and clamp cleanly.
        for _ in 0..10 {
            app.handle_mouse_wheel_headless(MouseScrollDelta::LineDelta(0.0, -5.0), 1.0);
        }
        assert_eq!(
            app.menu.selected_control_row,
            super::CONTROLS_ROW_COUNT - 1
        );
        // Scroll up while awaiting_rebind is suppressed.
        app.menu.awaiting_rebind = Some(rbr_formats::profile::BindAction::Throttle);
        assert!(!app.handle_mouse_wheel_headless(MouseScrollDelta::LineDelta(0.0, 2.0), 1.0));
        app.menu.awaiting_rebind = None;

        // Tab switch & SingleStage keyboard pane switch must clear stale `hovered_row` so
        // `MouseWheel` does not snap `Cars` focus back to `Stages`.
        app.menu.hovered_row = Some((rbr_render::MenuFocusPane::Stages, 2));
        let _ = app.menu.handle_key(KeyCode::Digit1, false);
        assert_eq!(app.menu.active_tab, rbr_render::MenuTab::SingleStage);
        assert!(
            app.menu.hovered_row.is_none(),
            "switching tabs must clear stale hovered_row"
        );
        app.menu.hovered_row = Some((rbr_render::MenuFocusPane::Stages, 0));
        let _ = app.menu.handle_key(KeyCode::ArrowRight, false);
        assert_eq!(app.menu.focus, rbr_render::MenuFocusPane::Cars);
        assert!(
            app.menu.hovered_row.is_none(),
            "SingleStage keyboard pane switch must clear stale hovered_row"
        );
        let stage_before_wheel = app.menu.selected_stage;
        let car_before_wheel = app.menu.selected_car;
        if app.menu.catalog.cars.len() > 1 {
            app.menu.selected_car = 0;
            assert!(app.handle_mouse_wheel_headless(MouseScrollDelta::LineDelta(0.0, -1.0), 1.0));
            assert_eq!(
                app.menu.focus,
                rbr_render::MenuFocusPane::Cars,
                "MouseWheel must keep Cars focus after keyboard pane switch"
            );
            assert_eq!(app.menu.selected_car, 1);
            assert_eq!(app.menu.selected_stage, stage_before_wheel);
            app.menu.selected_car = car_before_wheel;
        }

        // 3. Item 10: FreeFly mouse-drag yaw/pitch scaled by 1.0 / scale_factor matches 1x vs 2x.
        app.camera.yaw = 0.0;
        app.camera.pitch = 0.0;
        app.apply_free_cam_drag_delta(100.0, 50.0, 1.0);
        let (yaw_1x, pitch_1x) = (app.camera.yaw, app.camera.pitch);
        app.camera.yaw = 0.0;
        app.camera.pitch = 0.0;
        app.apply_free_cam_drag_delta(200.0, 100.0, 2.0);
        assert!((app.camera.yaw - yaw_1x).abs() < 1e-6);
        assert!((app.camera.pitch - pitch_1x).abs() < 1e-6);

        // 4. Item 14(b): opening menu via Tab resets mouse_dragging and last_cursor.
        app.menu.open = false;
        app.mouse_dragging = true;
        app.last_cursor = Some((320.0, 240.0));
        app.handle_key_input_headless(KeyCode::Tab, ElementState::Pressed, false);
        assert!(app.menu.open);
        assert!(!app.mouse_dragging);
        assert!(app.last_cursor.is_none());

        if root.is_dir() {
            let mut drive_cli = test_cli_args(root.clone());
            drive_cli.stage = Some("Maps/track-41_O".to_string());
            drive_cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
            drive_cli.drive = true;
            drive_cli.no_countdown = true;
            let (_scene, rig) = super::build_scene_and_rig(&drive_cli, None).expect("build rig");
            let mut drive_app =
                make_headless_viewer_app(&root, tmp_dir.join("saves_drive"), drive_cli, rig, None);

            // Item 12: trigger_full_restart zeroes both kb_steer_state and pad_steer_state.
            drive_app.input_mgr.set_steer_states(0.9, -0.6);
            drive_app.trigger_full_restart();
            assert_eq!(drive_app.input_mgr.steer_states(), (0.0, 0.0));

            // Item 14(b): opening pause menu via Esc resets mouse_dragging / last_cursor.
            drive_app.mouse_dragging = true;
            drive_app.last_cursor = Some((100.0, 100.0));
            drive_app.handle_key_input_headless(KeyCode::Escape, ElementState::Pressed, false);
            assert!(drive_app.pause_menu_open);
            assert!(!drive_app.mouse_dragging);
            assert!(drive_app.last_cursor.is_none());
            drive_app.pause_menu_open = false;

            // Item 14(c): CFH above 1.5 m/s shows a HUD warning notice instead of failing silently.
            {
                let r = drive_app.rig.as_mut().unwrap();
                r.session.banner = None;
                r.sim.state.linear_vel_phys = glam::Vec3::new(0.0, -12.0, 0.0);
            }
            drive_app.trigger_call_for_help();
            let cfh_banner = drive_app
                .rig
                .as_ref()
                .unwrap()
                .session
                .banner
                .as_ref()
                .expect("rejected high-speed CFH must show warning banner");
            assert_eq!(cfh_banner.title, "CALL FOR HELP");
            assert!(cfh_banner.subtitle.contains("STOP"));

            // Item 13: HUD mechanical alerts ([P]/[X]/[SHIFT]) reflect active ControlBindings.
            let mut custom_binds = rbr_formats::profile::ControlBindings::default();
            custom_binds.set(rbr_formats::profile::BindAction::SpareTyre, "KeyY");
            custom_binds.set(rbr_formats::profile::BindAction::IgnitionStarter, "KeyU");
            custom_binds.set(rbr_formats::profile::BindAction::Clutch, "KeyJ");
            drive_app.input_mgr.set_bindings(custom_binds.clone());
            {
                let r = drive_app.rig.as_mut().unwrap();
                r.sim.state.any_puncture = true;
                r.sim.state.wheels[0].puncture_state = rbr_physics::TyrePunctureState::Flat;
                r.sim.state.spare_wheels_remaining = 1;
            }
            let hud_punc = super::build_hud_state(
                drive_app.rig.as_ref().unwrap(),
                None,
                None,
                None,
                &custom_binds,
            );
            assert!(
                hud_punc
                    .mechanical_alert
                    .as_deref()
                    .is_some_and(|m| m.contains("[Y]") && !m.contains("[P]")),
                "puncture alert must use bound SpareTyre key [Y], got {:?}",
                hud_punc.mechanical_alert
            );
            {
                let r = drive_app.rig.as_mut().unwrap();
                r.sim.state.any_puncture = false;
                r.sim.state.wheels[0].puncture_state = rbr_physics::TyrePunctureState::Intact;
                r.sim.state.stalled = true;
            }
            let hud_stall = super::build_hud_state(
                drive_app.rig.as_ref().unwrap(),
                None,
                None,
                None,
                &custom_binds,
            );
            assert!(
                hud_stall
                    .mechanical_alert
                    .as_deref()
                    .is_some_and(|m| m.contains("[U]") && !m.contains("[X]")),
                "stalled alert must use bound IgnitionStarter key [U], got {:?}",
                hud_stall.mechanical_alert
            );
            drive_app.handle_key_input_headless(KeyCode::KeyK, ElementState::Pressed, false);
            let clutch_notice = drive_app
                .rig
                .as_ref()
                .unwrap()
                .session
                .banner
                .as_ref()
                .expect("KeyK must show clutch notice");
            assert!(
                clutch_notice.subtitle.contains("[J]") && clutch_notice.subtitle.contains("[U]"),
                "manual clutch notice must use active Clutch/Ignition bindings, got '{}'",
                clutch_notice.subtitle
            );

            // Item 13: Replay camera toggle honors BindAction::CycleCamera with KeyC fallback when unbound.
            let rec = rbr_formats::replay::ReplayRecording {
                header: rbr_formats::replay::ReplayHeader {
                    stage_spec: "Maps/track-41_O".to_string(),
                    car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                    physics_pack: "XSARA".to_string(),
                    stage_time_s: 1.0,
                    penalties_s: 0.0,
                    sample_hz: 30.0,
                },
                frames: vec![rbr_formats::replay::ReplayFrame {
                    time_s: 0.0,
                    car_origin_phys: [0.0; 3],
                    orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                    speed_kmh: 50.0,
                    engine_rpm: 4000.0,
                    gear_idx: 3,
                    surface_id: 0,
                    flags: 0,
                    throttle: 0.5,
                    brake: 0.0,
                    steer: 0.0,
                    handbrake: 0.0,
                    wheel_steer: [0.0; 4],
                    wheel_spin: [0.0; 4],
                    wheel_jounce: [0.0; 4],
                }],
            };
            let mut rcli = test_cli_args(root.clone());
            rcli.no_audio = true;
            let (_rscene, rrig) =
                super::build_replay_scene_from_recording(&rcli, rec, "cam_test", "dry")
                    .expect("build replay");
            let mut rapp =
                make_headless_viewer_app(&root, tmp_dir.join("saves_rpl"), rcli, None, Some(rrig));
            let mut rebind_cam = rbr_formats::profile::ControlBindings::default();
            rebind_cam.set(rbr_formats::profile::BindAction::CycleCamera, "KeyV");
            rapp.input_mgr.set_bindings(rebind_cam);
            let cam0 = rapp.replay_rig.as_ref().unwrap().cam_mode;
            rapp.handle_key_input_headless(KeyCode::KeyC, ElementState::Pressed, false);
            assert_eq!(
                rapp.replay_rig.as_ref().unwrap().cam_mode,
                cam0,
                "KeyC must not cycle replay camera while CycleCamera is rebound to KeyV"
            );
            rapp.handle_key_input_headless(KeyCode::KeyV, ElementState::Pressed, false);
            let cam1 = rapp.replay_rig.as_ref().unwrap().cam_mode;
            assert_ne!(cam1, cam0, "rebound CycleCamera (KeyV) must cycle replay camera");
            // Unbound CycleCamera falls back to KeyC.
            let mut unbound_cam = rbr_formats::profile::ControlBindings::default();
            unbound_cam.set(rbr_formats::profile::BindAction::CycleCamera, "");
            rapp.input_mgr.set_bindings(unbound_cam);
            rapp.handle_key_input_headless(KeyCode::KeyC, ElementState::Pressed, false);
            assert_ne!(
                rapp.replay_rig.as_ref().unwrap().cam_mode,
                cam1,
                "unbound CycleCamera must fall back to KeyC in replay mode"
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn cleanup_fast_s5v3_cli_replay_marshals_banners_cadence_panels_and_rpl_fallbacks() {
        use winit::event::ElementState;
        use winit::keyboard::KeyCode;

        // 1. Item 15: CLI rejects non-finite / <= 0 --drive-test and leading flags without <game_root>.
        for bad in ["NaN", "inf", "-inf", "0", "-0.0", "-3.5"] {
            assert!(
                super::parse_args_from(["game_root", "--drive-test", bad]).is_err(),
                "--drive-test {bad} must be rejected"
            );
        }
        assert!(
            super::parse_args_from(["--menu"]).is_err(),
            "leading --menu without <game_root> must return usage error"
        );
        assert!(
            super::parse_args_from(["--stage", "Maps/track-10_O"]).is_err(),
            "leading --stage without <game_root> must return usage error"
        );
        assert!(super::parse_args_from(["--list-inputs"]).is_ok());
        let ok_cli = super::parse_args_from(["game_root", "--drive-test", "2.5"]).unwrap();
        assert_eq!(ok_cli.drive_test_secs, Some(2.5));

        // 2. Item 19: --drive-test session cadence eliminates step-0 13.3 ms offset and sums exactly.
        assert_eq!(super::drive_test_session_step_dt(0, 300), None);
        assert_eq!(super::drive_test_session_step_dt(3, 300), None);
        assert!((super::drive_test_session_step_dt(4, 300).unwrap() - rbr_physics::FIXED_DT * 5.0).abs() < 1e-7);
        for total_steps in [1usize, 3, 5, 33, 300] {
            let sum: f32 = (0..total_steps)
                .filter_map(|s| super::drive_test_session_step_dt(s, total_steps))
                .sum();
            let expected = total_steps as f32 * rbr_physics::FIXED_DT;
            assert!(
                (sum - expected).abs() < 1e-5,
                "total_steps={total_steps}: cadence dt sum {sum} != expected {expected}"
            );
        }

        // 3. Item 20: multi-panel same-frame detach returns ALL newly detached panels.
        let mut prev = [false; 7];
        let now = [true, false, true, false, false, true, false];
        let (list, cnt) = super::take_newly_detached_panels(&now, &mut prev);
        assert_eq!(&list[..cnt], &[0, 2, 5]);
        assert_eq!(prev, now);
        let (_list2, cnt2) = super::take_newly_detached_panels(&now, &mut prev);
        assert_eq!(cnt2, 0, "already detached panels must not re-fire SFX");

        // 4. Item 22(b): uncataloged stage-<id> fallback formats _M for 71..=89 and _O otherwise.
        let empty_cat = rbr_formats::catalog::GameCatalog::default();
        assert_eq!(super::resolve_stage_spec_for_id(&empty_cat, 71), "Maps/track-71_M");
        assert_eq!(super::resolve_stage_spec_for_id(&empty_cat, 88), "Maps/track-88_M");
        assert_eq!(super::resolve_stage_spec_for_id(&empty_cat, 89), "Maps/track-89_M");
        assert_eq!(super::resolve_stage_spec_for_id(&empty_cat, 41), "Maps/track-41_O");
        assert_eq!(super::resolve_stage_spec_for_id(&empty_cat, 10), "Maps/track-10_O");

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_dir = std::env::temp_dir().join(format!(
            "rbr_cleanup_s5v3_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        // 5. Item 17: car-only preview (`cli.stage.is_none()`) skips spawn_stage_start_marshals.
        let mut car_only_cli = test_cli_args(root.clone());
        car_only_cli.stage = None;
        car_only_cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        let (car_scene, car_rig) =
            super::build_scene_and_rig(&car_only_cli, None).expect("build car-only scene");
        assert!(car_rig.is_none());
        assert!(
            car_scene.animated_characters.iter().all(|c| matches!(
                c.behavior,
                rbr_render::scene::CharacterBehaviorKind::InteriorDriver
                    | rbr_render::scene::CharacterBehaviorKind::InteriorCoDriver
            )),
            "car-only preview must not spawn trackside start marshals/spectators, got {:?}",
            car_scene
                .animated_characters
                .iter()
                .map(|c| (&c.name, c.behavior))
                .collect::<Vec<_>>()
        );

        // 6. Item 18: pressing SpareTyre (P) during Countdown or Finished must NOT overwrite banner.
        let mut cd_cli = test_cli_args(root.clone());
        cd_cli.stage = Some("Maps/track-41_O".to_string());
        cd_cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cd_cli.drive = true;
        cd_cli.no_countdown = false;
        let (_s, cd_rig) = super::build_scene_and_rig(&cd_cli, None).expect("build countdown rig");
        let mut cd_app =
            make_headless_viewer_app(&root, tmp_dir.join("saves_cd"), cd_cli, cd_rig, None);
        assert!(matches!(
            cd_app.rig.as_ref().unwrap().session.phase,
            rbr_gameplay::StagePhase::Countdown { .. }
        ));
        let orig_cd_title = cd_app
            .rig
            .as_ref()
            .unwrap()
            .session
            .banner
            .as_ref()
            .map(|b| b.title.clone());
        cd_app.handle_key_input_headless(KeyCode::KeyP, ElementState::Pressed, false);
        assert_eq!(
            cd_app
                .rig
                .as_ref()
                .unwrap()
                .session
                .banner
                .as_ref()
                .map(|b| b.title.clone()),
            orig_cd_title,
            "SpareTyre during Countdown must not overwrite Countdown banner"
        );
        // Transition to Finished and press P -> Finish banner must stay intact.
        {
            let r = cd_app.rig.as_mut().unwrap();
            r.session.phase = rbr_gameplay::StagePhase::Running;
            let _ = r.session.finish_now();
        }
        let orig_fin_title = cd_app
            .rig
            .as_ref()
            .unwrap()
            .session
            .banner
            .as_ref()
            .map(|b| b.title.clone());
        cd_app.handle_key_input_headless(KeyCode::KeyP, ElementState::Pressed, false);
        assert_eq!(
            cd_app
                .rig
                .as_ref()
                .unwrap()
                .session
                .banner
                .as_ref()
                .map(|b| b.title.clone()),
            orig_fin_title,
            "SpareTyre during Finished must not overwrite Finish banner"
        );

        // 7. Items 16 & 21: --replay --screenshot skips unused headless AudioEngine;
        //    empty interactive replay shows clear EMPTY REPLAY banner & title;
        //    non-empty replay updates window title instead of staying frozen on previous driven stage.
        let empty_rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "XSARA".to_string(),
                stage_time_s: 0.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: Vec::new(),
        };
        let mut shot_cli = test_cli_args(root.clone());
        shot_cli.no_audio = false;
        shot_cli.screenshot = Some(tmp_dir.join("shot.png"));
        let (_es, empty_rrig) = super::build_replay_scene_from_recording(
            &shot_cli,
            empty_rec,
            "empty_test",
            "dry",
        )
        .expect("build empty replay");
        assert!(
            empty_rrig.audio.is_none(),
            "--replay --screenshot must skip creating unused headless AudioEngine"
        );
        let empty_hud = super::build_empty_replay_hud_state(&empty_rrig);
        assert_eq!(
            empty_hud.banner.as_ref().map(|b| b.title.as_str()),
            Some("EMPTY REPLAY")
        );
        let mut eapp = make_headless_viewer_app(
            &root,
            tmp_dir.join("saves_empty"),
            shot_cli,
            None,
            Some(empty_rrig),
        );
        eapp.last_window_title = "RBR Native | OldDrivenCar | 01:23.45".to_string();
        eapp.update_frame(1.0 / 60.0);
        assert!(
            eapp.last_window_title.contains("EMPTY REPLAY"),
            "empty interactive replay must update title, got '{}'",
            eapp.last_window_title
        );
        assert_eq!(
            eapp.menu.status_message.as_deref(),
            Some("EMPTY REPLAY RECORDING (0 FRAMES)")
        );

        // Non-empty replay updates window title away from prior driven stage telemetry.
        let non_empty_rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "XSARA".to_string(),
                stage_time_s: 5.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![rbr_formats::replay::ReplayFrame {
                time_s: 0.0,
                car_origin_phys: [0.0; 3],
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                speed_kmh: 95.0,
                engine_rpm: 6100.0,
                gear_idx: 4,
                surface_id: 0,
                flags: 0,
                throttle: 0.8,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            }],
        };
        let mut live_rcli = test_cli_args(root.clone());
        live_rcli.no_audio = true;
        let mut rapp =
            make_headless_viewer_app(&root, tmp_dir.join("saves_title"), live_rcli, None, None);
        rapp.last_window_title = "RBR Native | OldDrivenCar | 02:11.00 | 140 km/h".to_string();
        rapp.execute_menu_command_headless(super::MenuCommand::LaunchReplayRecording {
            recording: Box::new(non_empty_rec),
            label: "title_test".to_string(),
        });
        assert!(
            rapp.last_window_title.contains("REPLAY:")
                && rapp.last_window_title.contains("95 km/h")
                && rapp.last_window_title.contains("G3")
                && !rapp.last_window_title.contains("OldDrivenCar"),
            "LaunchReplayRecording must immediately replace prior driven stage title, got '{}'",
            rapp.last_window_title
        );
        // Quarter-step replay speed (0.25x) must format as "0.25X" / "0.25x" (never "0.2X" / "0.2x").
        {
            let rrig = rapp.replay_rig.as_mut().unwrap();
            rrig.player.speed_scale = 0.25;
            let pose = rrig.player.sample_at(0.0).expect("pose");
            let hud_q = super::build_replay_hud_state(rrig, &pose);
            assert_eq!(hud_q.penalty_text.as_deref(), Some("0.25X"));
            let title_q = super::format_replay_window_title(rrig, Some(&pose));
            assert!(
                title_q.contains("(0.25x PLAY)"),
                "0.25x replay title must display 0.25x, got '{title_q}'"
            );
            rrig.player.speed_scale = 0.5;
            let hud_h = super::build_replay_hud_state(rrig, &pose);
            assert_eq!(hud_h.penalty_text.as_deref(), Some("0.5X"));
            assert!(super::format_replay_window_title(rrig, Some(&pose)).contains("(0.5x PLAY)"));
        }

        // 8. Item 22(a): resimulate_rpl_to_recording normalizes bare folder `--car XSARA`.
        let mut rpl_rec = rbr_formats::replay::RplInputRecorder::new();
        for _ in 0..15 {
            rpl_rec.push_frame(
                rbr_formats::replay::RplControlFrame {
                    throttle: 0.6,
                    ..rbr_formats::replay::RplControlFrame::default()
                },
                [0.0, 0.0, 0.0],
            );
        }
        let rpl = rpl_rec.finish("Loch Ard", 41, 0, 0, 0, 300, None);
        let mut bare_car_cli = test_cli_args(root.clone());
        bare_car_cli.stage = Some("Maps/track-41_O".to_string());
        bare_car_cli.car = Some("XSARA".to_string());
        let resim = super::resimulate_rpl_to_recording(&bare_car_cli, &rpl, "bare_car")
            .expect("bare folder --car XSARA must normalize and resimulate cleanly");
        assert!(
            resim.header.car_path.to_ascii_lowercase().ends_with("xsara.sgc"),
            "resimulate_rpl_to_recording must store normalized .sgc path, got '{}'",
            resim.header.car_path
        );

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn fast_s5r1_transform_car_cam_def_honors_roll_near_plane_and_z_up_artifact_guard() {
        use glam::{Mat4, Vec3};
        let rolled_body = Mat4::from_rotation_z(30.0f32.to_radians());
        let expected_car_up = rolled_body.transform_vector3(Vec3::Y).normalize();

        // 1. Standard Y-up `<car>.ini` camera with `Near = 0.0831`.
        let def_standard = rbr_formats::ini::CarCameraDef {
            fov_rad: 1.308997,
            near: 0.0831,
            pos: [0.0, 0.82, -1.35],
            target: [0.0, 0.67, -5.05],
            up: [0.0, 1.0, 0.0],
            show_exterior: true,
        };
        let (_, _, cam_std) =
            super::transform_car_cam_def(&def_standard, rolled_body, 0.0, 16.0 / 9.0);
        assert!(
            cam_std.up_vector().dot(expected_car_up) > 0.99,
            "standard car camera must roll with chassis body_mat: got {:?}, expected {:?}",
            cam_std.up_vector(),
            expected_car_up
        );
        assert!(
            (cam_std.effective_near_plane() - 0.0831).abs() < 1e-5,
            "camera must propagate <car>.ini Near (0.0831), got {}",
            cam_std.effective_near_plane()
        );

        // 2. Z-up exporter artifact (`Up = [0.0, 0.049457, 0.998776]`, shipped in 124_Abarth_RGT.ini)
        // must NOT tilt/flip the camera; matches `RBR!0x004663f0` car-roof up.
        let def_z_up = rbr_formats::ini::CarCameraDef {
            fov_rad: 1.308997,
            near: 0.1101,
            pos: [0.352368, 0.855047, -0.705047],
            target: [0.339627, 0.604750, -3.726423],
            up: [0.0, 0.049457, 0.998776],
            show_exterior: true,
        };
        let (_, _, cam_zup) =
            super::transform_car_cam_def(&def_z_up, rolled_body, 0.0, 16.0 / 9.0);
        assert!(
            cam_zup.up_vector().dot(expected_car_up) > 0.99,
            "Z-up exporter Up artifact must fall back cleanly to car-body up: got {:?}, expected {:?}",
            cam_zup.up_vector(),
            expected_car_up
        );
        assert!((cam_zup.effective_near_plane() - 0.1101).abs() < 1e-5);

        // 3. Explicit valid Y-up tilted `CarCameraDef::up` (e.g. slight local tilt) is honored.
        let tilt_up = Vec3::new(0.25, 0.9682458, 0.0).normalize();
        let def_tilted = rbr_formats::ini::CarCameraDef {
            up: tilt_up.to_array(),
            ..def_standard
        };
        let (_, _, cam_tilted) =
            super::transform_car_cam_def(&def_tilted, Mat4::IDENTITY, 0.0, 16.0 / 9.0);
        assert!(
            cam_tilted.up_vector().dot(tilt_up) > 0.99,
            "explicit valid Y-up CarCameraDef::up tilt must be honored: got {:?}, expected {:?}",
            cam_tilted.up_vector(),
            tilt_up
        );
    }

    #[test]
    fn s5b_l9_replay_digidash_layout_paused_banner_when_hud_hidden_and_rain_wipers() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let frame = sample_replay_frame();
        let rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 5.0,
                penalties_s: 0.0,
                sample_hz: 30.0,
            },
            frames: vec![frame, {
                let mut f2 = frame;
                f2.time_s = 5.0;
                f2
            }],
        };

        let mut cli = test_cli_args(root.clone());
        cli.weather = Some(rbr_formats::ini::WeatherPresetKind::HeavyRain);
        cli.no_audio = true;
        let (scene, mut rrig) =
            super::build_replay_scene_from_recording(&cli, rec, "s5b_l9_test", "wet")
                .expect("build rain replay scene");

        // 1. ReplayRig loads canonical 1280 digidash & minidash layouts and passes them into HudState.
        let vis_rev_max_x = rrig
            .digidash_layout
            .rev_led_pos
            .iter()
            .filter(|p| p[0] < 450 && p[1] < 450)
            .map(|p| p[0])
            .max()
            .unwrap_or(0);
        assert!(
            vis_rev_max_x >= 300,
            "replay must load canonical 1280 digidash layout"
        );

        rrig.show_hud = false;
        rrig.player.paused = true;
        rrig.cam_mode = super::DriveCameraMode::Cockpit;
        let pose = rrig.player.sample_at(0.4).expect("sample replay pose");
        let hud = super::build_replay_hud_state(&rrig, &pose);
        assert!(hud.digidash_layout.is_some() && hud.minidash_layout.is_some());
        assert_eq!(hud.dash_mode, super::HudDashMode::Off);
        assert_eq!(
            hud.banner.as_ref().map(|b| b.title.as_str()),
            Some("REPLAY PAUSED")
        );

        // 2. sync_renderer_to_replay_pose submits HudDashMode::Off (keeping REPLAY PAUSED visible)
        //    and animates replay wipers in HeavyRain.
        let mut renderer = super::Renderer::new_headless(&scene).expect("headless replay renderer");
        rrig.player.time_s = 0.5;
        super::sync_renderer_to_replay_pose(&mut renderer, &rrig, &pose, glam::Vec3::ZERO, 0.05);
        let cam = super::Camera::look_at(
            scene.start_pose.position - scene.start_pose.forward * 5.0 + glam::Vec3::Y * 1.8,
            scene.start_pose.position + glam::Vec3::Y * 0.8,
            55.0,
        );
        let _ = renderer
            .render_to_rgba8(640, 360, &cam)
            .expect("render paused hidden-HUD replay frame");
        assert!(
            renderer.last_hud_quad_count() > 20,
            "REPLAY PAUSED banner must still emit HUD quads when show_hud=false (quads={})",
            renderer.last_hud_quad_count()
        );
    }

    #[test]
    fn s6_soak_1_classic_btb_classic_hot_reload_and_night_weather_isolation() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file()
            || !root.join("Maps/track-51_O.col").is_file()
            || !root.join("RX_CONTENT/Tracks/Bareyo/driveline.ini").is_file()
        {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s6_soak1_hotreload_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        // Start with `--night` + `--verify-determinism` + wet rain on Classic track-41_O.
        let mut cli = test_cli_args(root.clone());
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.condition = "wet".to_string();
        cli.night_dusk = 0.94;
        cli.verify_determinism = true;
        cli.no_audio = false;

        let (scene1, rig1) =
            super::build_scene_and_rig(&cli, None).expect("build initial night classic stage");
        // S6-SOAK-5: audio must start paused during blocking load so no 1100 RPM idle blast leaks.
        if let Some(rig_ref) = rig1.as_ref()
            && let Some(audio) = rig_ref.audio.as_ref()
        {
            let load_buf = audio.mix_offline(256);
            let peak = load_buf.iter().fold(0.0f32, |m, &s| m.max(s.abs()));
            assert!(
                peak <= 1e-6,
                "newly constructed DrivingRig audio must stay paused during load (peak={peak})"
            );
        }

        let renderer = super::Renderer::new_headless(&scene1).expect("headless GPU renderer");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig1, None);
        app.scene = scene1;
        app.renderer = Some(renderer);
        app.last_window_title = "RBR Replay | Stale Title".to_string();
        app.pause_menu_hovered = Some(2);
        app.menu_wheel_accum = 37.5;

        // Accumulate raindrops, skidmarks, chassis deformation & detached panel in stage 1.
        if let Some(rig) = app.rig.as_mut() {
            rig.sim.state.damage.deform_zones[0] = 0.6;
            rig.sim.state.damage.deform_revision = 1;
            rig.sim.state.damage.panel_detached[0] = true;
            let wheel_fx = super::build_wheel_effect_inputs(
                &rig.sim,
                app.scene.car_ini.as_ref(),
                app.scene.car_ground_offset_y,
            );
            if let Some(r) = app.renderer.as_mut() {
                r.update_effects(&wheel_fx, 0.05);
                for _ in 0..8 {
                    r.update_windscreen(
                        0.08,
                        rbr_render::WindscreenOverlayInput {
                            visible: true,
                            precip_intensity: 1.0,
                            is_snow: false,
                            speed_mps: 18.0,
                            water_depth_m: 0.0,
                            wiper_angle_rad: 0.4,
                            wipers_active: true,
                            crack_damage: 0.5,
                        },
                    );
                }
                assert!(r.windscreen_drop_count() > 0);
            }
        }

        // Transition 1: Hot-reload Classic Night Wet -> BTB Bareyo Dry via MenuCommand::LaunchDrive.
        let quit = app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "RX_CONTENT/Tracks/Bareyo".to_string(),
            car_sgc: "Cars/124_Abarth_RGT/124_Abarth_RGT.sgc".to_string(),
            condition: "dry".to_string(),
            wet_water_override: None,
            countdown: false,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        assert!(!quit);
        let btb_rig = app.rig.as_ref().expect("BTB driving rig loaded");
        // S6-SOAK-1: --night / --verify-determinism must NOT leak across menu LaunchDrive.
        assert!(
            btb_rig.night_dusk.abs() < 1e-6,
            "night_dusk leaked from CLI --night into menu-launched BTB stage: {}",
            btb_rig.night_dusk
        );
        // S6-SOAK-10: transient title/hover/wheel state must clear immediately.
        assert!(app.last_window_title.is_empty());
        assert!(app.pause_menu_hovered.is_none());
        assert_eq!(app.menu_wheel_accum, 0.0);
        // Zero leaked drops, skids, or body deformation across GPU hot-reload.
        assert!(btb_rig.sim.state.damage.deform_zones.iter().all(|&d| d == 0.0));
        assert!(btb_rig.sim.state.damage.panel_detached.iter().all(|&d| !d));
        let btb_renderer = app
            .renderer
            .as_mut()
            .expect("reloaded BTB headless GPU renderer");
        assert_eq!(btb_renderer.windscreen_drop_count(), 0);
        assert_eq!(btb_renderer.effect_counts(), (0, 0));
        let cam_btb = super::Camera::from_preset(super::CameraPreset::Chase, app.scene.start_pose);
        let rgba_btb = btb_renderer
            .render_to_rgba8(320, 180, &cam_btb)
            .expect("render reloaded BTB frame");
        assert_eq!(rgba_btb.len(), 320 * 180 * 4);

        // Transition 2: Hot-reload BTB Bareyo Dry -> Classic Snow (track-51_O) Wet.
        let quit2 = app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "Maps/track-51_O".to_string(),
            car_sgc: "Cars/IMPREZA03/IMPREZA03.sgc".to_string(),
            condition: "wet".to_string(),
            wet_water_override: None,
            countdown: false,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        assert!(!quit2);
        let snow_rig = app.rig.as_ref().expect("Snow classic rig loaded");
        assert!(snow_rig.night_dusk.abs() < 1e-6);
        assert!(snow_rig.ghost.is_none());
        let snow_renderer = app.renderer.as_mut().expect("reloaded snow GPU renderer");
        assert_eq!(snow_renderer.windscreen_drop_count(), 0);
        let cam_snow = super::Camera::from_preset(super::CameraPreset::Chase, app.scene.start_pose);
        let rgba_snow = snow_renderer
            .render_to_rgba8(320, 180, &cam_snow)
            .expect("render reloaded classic snow frame");
        assert_eq!(rgba_snow.len(), 320 * 180 * 4);

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn s6_soak_2_drive_pause_cfh_restart_finish_campaign_service_park_next_leg() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s6_soak2_campaign_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut cli = test_cli_args(root.clone());
        cli.no_audio = false;
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);

        // Start a Championship rally via [2] RALLY tab so Service Park + damage carry-over run.
        app.menu.open = true;
        app.menu.active_tab = super::MenuTab::Rally;
        let launch_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(launch_cmd, super::MenuCommand::LaunchDrive { .. }));
        app.execute_menu_command_headless(launch_cmd);
        assert!(app.rig.is_some(), "Rally SS1 must launch cleanly");
        app.renderer = Some(
            super::Renderer::new_headless(&app.scene).expect("headless GPU renderer for SS1"),
        );

        // Hold full-left steer to latch kb_steer_state, then Pause -> Resume (S6-SOAK-3):
        // must clear latched steering immediately.
        app.keys_down.insert(winit::keyboard::KeyCode::KeyA);
        for _ in 0..8 {
            let _ = app.input_mgr.poll(&app.keys_down, true, true, false, 0.0, 0.05);
        }
        assert!(app.input_mgr.poll(&app.keys_down, true, true, false, 0.0, 0.05).0.steer > 0.3);

        app.pause_menu_open = true;
        app.keys_down.clear();
        let _ = app.activate_pause_menu_choice_headless(0);
        assert!(!app.pause_menu_open);
        assert!(
            app.input_mgr
                .poll(&app.keys_down, true, true, false, 0.0, 1.0 / 60.0)
                .0
                .steer
                .abs()
                < 1e-6,
            "Pause->Resume must clear latched kb_steer_state"
        );

        // Re-latch steer, bump gear to 4, puncture FL tyre, advance wipers mid-sweep, add drops &
        // record a replay frame.
        app.keys_down.insert(winit::keyboard::KeyCode::KeyA);
        for _ in 0..8 {
            let _ = app.input_mgr.poll(&app.keys_down, true, true, false, 0.0, 0.05);
        }
        if let Some(rig) = app.rig.as_mut() {
            rig.sim.state.gear_idx = 4;
            rig.sim.state.damage.radiator_damage = 0.45;
            rig.sim.state.damage.turbo_damage = 0.30;
            rig.sim.set_wipers(true);
            rig.sim
                .step_fixed(&rig.stage_collision, rbr_physics::CarInputs::default(), 0.25);
            rig.sim.inflict_puncture(rbr_physics::WheelId::FrontLeft, false);
            assert!(rig.sim.state.wheels[0].puncture_state != rbr_physics::TyrePunctureState::Intact);
            rig.recorder.record_step(
                0.5,
                &rig.sim.state,
                &rbr_physics::CarInputs::default(),
                0.1,
            );
            assert!(rig.recorder.frame_count() > 0);
        }
        if let Some(r) = app.renderer.as_mut() {
            for _ in 0..6 {
                r.update_windscreen(
                    0.08,
                    rbr_render::WindscreenOverlayInput {
                        visible: true,
                        precip_intensity: 1.0,
                        is_snow: false,
                        speed_mps: 15.0,
                        water_depth_m: 0.0,
                        wiper_angle_rad: 0.5,
                        wipers_active: true,
                        crack_damage: 0.0,
                    },
                );
            }
            assert!(r.windscreen_drop_count() > 0);
        }

        // Call-for-Help (S6-SOAK-3 & S6-SOAK-4): resets steer, resets gear/audio cleanly,
        // preserves tyre puncture (retail CFH rule).
        app.keys_down.clear();
        app.trigger_call_for_help();
        assert!(
            app.input_mgr
                .poll(&app.keys_down, true, true, false, 0.0, 1.0 / 60.0)
                .0
                .steer
                .abs()
                < 1e-6,
            "CFH must clear latched steering"
        );
        {
            let rig = app.rig.as_ref().unwrap();
            assert_eq!(rig.sim.state.gear_idx, 2);
            assert!(
                rig.sim.state.wheels[0].puncture_state != rbr_physics::TyrePunctureState::Intact,
                "CFH must preserve puncture state"
            );
        }

        // Full Restart (`R`, S6-SOAK-7): restores spares=2, clears recorder, clears windscreen
        // drops & resets wiper phase to 0.0.
        app.trigger_full_restart();
        {
            let rig = app.rig.as_ref().unwrap();
            assert_eq!(rig.sim.state.spare_wheels_remaining, 2);
            assert_eq!(
                rig.sim.state.wheels[0].puncture_state,
                rbr_physics::TyrePunctureState::Intact
            );
            assert_eq!(rig.recorder.frame_count(), 0);
            assert!(
                rig.sim.state.wiper_angle_rad.abs() < 1e-5,
                "Full restart must reset wiper phase to parked 0.0 (got {})",
                rig.sim.state.wiper_angle_rad
            );
        }
        assert_eq!(app.renderer.as_ref().unwrap().windscreen_drop_count(), 0);

        // Finish campaign stages with damage until Service Park opens, verify one-shot token blocks
        // duplicate submit, repair a subset, and launch next leg verifying repaired vs carried damage.
        let mut entered_service = false;
        let carry_dmg = rbr_physics::VehicleDamageState {
            radiator_damage: 0.55,
            turbo_damage: 0.40,
            ..rbr_physics::VehicleDamageState::default()
        };
        for leg in 0..4 {
            let rig = app.rig.as_ref().unwrap();
            let spec = rig.stage_spec.clone();
            let car = rig.car_sgc.clone();
            let pack = rig.sim.config.name.clone();
            let prof = rig.launching_profile_name.clone();
            let tok = rig.run_attempt_token;
            let (pb, _) = app.menu.submit_finish_for_context(
                &spec,
                140.0 + leg as f32,
                0.0,
                None,
                None,
                &pack,
                Some(&car),
                Some(&prof),
                None,
                carry_dmg,
                None,
                tok,
                false,
            );
            assert!(pb || leg > 0);
            // Duplicate submit with None token must NOT advance campaign or overwrite PB.
            let stages_before = app.menu.active_profile().unwrap().stages_completed;
            let (dup_pb, _) = app.menu.submit_finish_for_context(
                &spec,
                80.0,
                0.0,
                None,
                None,
                &pack,
                Some(&car),
                Some(&prof),
                None,
                carry_dmg,
                None,
                None,
                false,
            );
            assert!(!dup_pb);
            assert_eq!(
                app.menu.active_profile().unwrap().stages_completed,
                stages_before
            );

            if app.menu.in_service_park() {
                entered_service = true;
                break;
            }
            app.menu.active_tab = super::MenuTab::Rally;
            let next_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
            assert!(matches!(next_cmd, super::MenuCommand::LaunchDrive { .. }));
            app.execute_menu_command_headless(next_cmd);
        }
        assert!(entered_service, "Campaign must enter Service Park at leg break");

        // In Service Park: toggle first damaged item so one channel stays damaged while the other
        // is repaired, press Enter once to commit Service Park repairs, then Enter again to launch
        // the next leg with the post-service damage state.
        app.menu.active_tab = super::MenuTab::Rally;
        let _ = app.menu.handle_key(winit::keyboard::KeyCode::Space, false);
        let commit_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(commit_cmd, super::MenuCommand::None));
        assert!(
            !app.menu.in_service_park(),
            "Committing Service Park repairs must exit Service Park mode"
        );
        let next_leg_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(
            matches!(next_leg_cmd, super::MenuCommand::LaunchDrive { initial_damage: Some(_), .. }),
            "Post-Service-Park launch must pass carried post-service damage state: {next_leg_cmd:?}"
        );
        app.execute_menu_command_headless(next_leg_cmd);
        let next_dmg = app.rig.as_ref().unwrap().sim.state.damage;
        let repaired_one = next_dmg.radiator_damage < 0.55 || next_dmg.turbo_damage < 0.40;
        let carried_one = next_dmg.radiator_damage >= 0.50 || next_dmg.turbo_damage >= 0.35;
        assert!(
            repaired_one && carried_one,
            "partial Service Park repair must restore selected channel and carry unselected damage (rad={}, turbo={})",
            next_dmg.radiator_damage,
            next_dmg.turbo_damage
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn s6_soak_3_drive_pb_replay_rpl_gho_seek_wrap_return_to_drive_ghost_toggle() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() || !root.join("ghosts.rbz").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s6_soak3_replays_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut cli = test_cli_args(root.clone());
        cli.no_audio = false;
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);

        // Select a non-Impreza car (124_Abarth_RGT) on Tab 1 so S6-SOAK-2 leakage would be obvious.
        if let Some(ab_idx) = app
            .menu
            .catalog
            .cars
            .iter()
            .position(|c| c.sgc_rel_path.to_ascii_lowercase().contains("abarth"))
        {
            app.menu.selected_car = ab_idx;
        }

        // 1. Open [6] REPLAYS and launch shipped `ghosts.rbz::Ghosts/rb_41.gho` (car_slot = 5 -> Impreza03).
        app.menu.open = true;
        app.menu.active_tab = super::MenuTab::Replays;
        let gho_idx = app
            .menu
            .replay_items
            .iter()
            .position(|it| {
                matches!(
                    &it.source,
                    super::menu::ReplayBrowserSource::RbzGhost { entry, .. }
                        if entry.to_ascii_lowercase().contains("rb_41.gho")
                )
            })
            .expect("rb_41.gho present in ghosts.rbz replay browser");
        app.menu.selected_replay_row = gho_idx;
        let gho_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        // S6-SOAK-2: header.car_path must carry `car-slot-5`, NOT Tab 1's `124_Abarth_RGT.sgc`.
        match &gho_cmd {
            super::MenuCommand::LaunchReplayRecording { recording, .. } => {
                assert_eq!(recording.header.car_path, "car-slot-5");
                assert_eq!(recording.header.physics_pack, "slot-5");
                let (resolved_car, _) = super::resolve_ghost_car_and_tyre(
                    &root,
                    &recording.header.car_path,
                    &recording.header.physics_pack,
                    "Cars/124_Abarth_RGT/124_Abarth_RGT.sgc",
                    None,
                    rbr_physics::StageSurface::Gravel,
                );
                assert!(
                    resolved_car.to_ascii_lowercase().contains("impreza"),
                    "car-slot-5 must resolve to Impreza03, not Tab 1 Abarth (got '{resolved_car}')"
                );
            }
            other => panic!("expected LaunchReplayRecording for rb_41.gho, got {other:?}"),
        }
        app.execute_menu_command_headless(gho_cmd);
        assert!(app.replay_rig.is_some(), "rb_41.gho replay loaded");
        app.renderer = Some(
            super::Renderer::new_headless(&app.scene).expect("headless GPU renderer for replay"),
        );

        // Accumulate raindrops on replay windscreen, then trigger restart (`trigger_full_restart`)
        // and verify S6-SOAK-7 clears windscreen drops cleanly.
        if let Some(r) = app.renderer.as_mut() {
            for _ in 0..6 {
                r.update_windscreen(
                    0.08,
                    rbr_render::WindscreenOverlayInput {
                        visible: true,
                        precip_intensity: 1.0,
                        is_snow: false,
                        speed_mps: 20.0,
                        water_depth_m: 0.0,
                        wiper_angle_rad: 0.45,
                        wipers_active: true,
                        crack_damage: 0.0,
                    },
                );
            }
            assert!(r.windscreen_drop_count() > 0);
        }
        app.trigger_full_restart();
        assert_eq!(
            app.renderer.as_ref().unwrap().windscreen_drop_count(),
            0,
            "Replay restart must clear windscreen drops/wiper trails"
        );

        // 2. Press `KeyG` on rb_41.gho to Race Ghost -> LaunchDrive WITH ghost_recording (`car-slot-5`),
        //    then LaunchDrive WITHOUT ghost -> confirm ghost is cleanly dropped.
        app.menu.open = true;
        app.menu.active_tab = super::MenuTab::Replays;
        app.menu.selected_replay_row = gho_idx;
        let race_ghost_cmd = app.menu.handle_key(winit::keyboard::KeyCode::KeyG, false);
        match &race_ghost_cmd {
            super::MenuCommand::LaunchDrive {
                ghost_recording: Some(rec),
                ..
            } => {
                assert_eq!(rec.header.car_path, "car-slot-5");
            }
            other => panic!("expected LaunchDrive with ghost_recording, got {other:?}"),
        }
        app.execute_menu_command_headless(race_ghost_cmd);
        assert!(app.replay_rig.is_none());
        assert!(app.rig.as_ref().unwrap().ghost.is_some());

        app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "Maps/track-41_O".to_string(),
            car_sgc: "Cars/XSARA/XSARA.sgc".to_string(),
            condition: "dry".to_string(),
            wet_water_override: None,
            countdown: false,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        assert!(
            app.rig.as_ref().unwrap().ghost.is_none(),
            "Subsequent non-ghost launch must not retain prior ghost player"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn s6_soak_4_rally_school_fail_retry_pass_next_lesson_to_single_stage() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-81_M.col").is_file() || !root.join("Maps/track-41_O.col").is_file()
        {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s6_soak4_school_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut cli = test_cli_args(root.clone());
        cli.no_audio = true;
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);

        // 1. Launch Rally School B1 (`track-81_M`) and verify instructor ghost car-slot identity +
        //    authored school setup override + active SchoolTriggerSession.
        app.menu.open = true;
        app.menu.active_tab = super::MenuTab::School;
        let b1_idx = app
            .menu
            .school
            .lessons
            .iter()
            .position(|l| l.code == "B1")
            .expect("B1 lesson");
        app.menu.selected_lesson = b1_idx;
        let b1_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        match &b1_cmd {
            super::MenuCommand::LaunchDrive {
                stage_spec,
                ghost_recording,
                setup_override,
                ..
            } => {
                assert_eq!(stage_spec, "Maps/track-81_M");
                assert!(matches!(
                    setup_override,
                    Some(super::menu::LaunchSetupOverride::Authored(_))
                ));
                if let Some(rec) = ghost_recording {
                    assert!(
                        rec.header.car_path.starts_with("car-slot-"),
                        "School instructor ghost must carry car-slot-N, got '{}'",
                        rec.header.car_path
                    );
                }
            }
            other => panic!("expected School B1 LaunchDrive, got {other:?}"),
        }
        app.execute_menu_command_headless(b1_cmd);
        assert!(app.school_tracker.is_some());
        assert!(matches!(
            app.menu.active_run_mode,
            super::ActiveRunMode::RallySchool { lesson_idx } if lesson_idx == b1_idx
        ));

        // 2. Fail attempt -> submit Failed outcome -> verify no medal awarded -> Retry via `R`
        //    clears school tracker outcome cleanly.
        let tok = app.rig.as_ref().unwrap().run_attempt_token;
        let _ = app.menu.submit_finish(
            "Maps/track-81_M",
            22.0,
            0.0,
            None,
            None,
            "IMPREZA03",
            None,
            rbr_physics::VehicleDamageState::default(),
            Some(Err("MISSED STOP BOX".to_string())),
            tok,
        );
        assert!(matches!(
            app.menu.last_school_outcome,
            Some(super::menu::SchoolAttemptOutcome::Failed(_))
        ));
        assert_eq!(
            app.menu.school.lessons[b1_idx].medal,
            rbr_gameplay::SchoolMedal::None
        );

        app.trigger_full_restart();
        assert!(app.school_tracker.is_some());
        assert!(app.menu.last_school_outcome.is_none());

        // 3. Pass B1 -> transition to Single Stage -> verify school_tracker is cleared and
        //    ActiveRunMode returns to SingleStage.
        let retry_tok = app.rig.as_ref().unwrap().run_attempt_token;
        let _ = app.menu.submit_finish(
            "Maps/track-81_M",
            14.0,
            0.0,
            None,
            None,
            "IMPREZA03",
            None,
            rbr_physics::VehicleDamageState::default(),
            Some(Ok(rbr_gameplay::SchoolMedal::Gold)),
            retry_tok,
        );
        assert_eq!(
            app.menu.school.lessons[b1_idx].medal,
            rbr_gameplay::SchoolMedal::Gold
        );

        app.menu.open = true;
        app.menu.active_tab = super::MenuTab::SingleStage;
        let ss_cmd = app.menu.handle_key(winit::keyboard::KeyCode::Enter, false);
        assert!(matches!(ss_cmd, super::MenuCommand::LaunchDrive { .. }));
        app.execute_menu_command_headless(ss_cmd);
        assert!(
            app.school_tracker.is_none(),
            "Launching Single Stage after Rally School must clear school_tracker"
        );
        assert_eq!(app.menu.active_run_mode, super::ActiveRunMode::SingleStage);

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn s6_soak_5_profile_switch_voice_pack_rebinds_focus_loss_and_hotseat_service_isolation() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_s6_soak5_profile_controls_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);

        let mut cli = test_cli_args(root.clone());
        cli.no_audio = false;
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);

        // Two distinct profiles: ALICE (0) and BOB (1).
        app.menu.profiles[0].name = "ALICE".to_string();
        app.menu.profiles.push(rbr_formats::profile::DriverProfile {
            name: "BOB".to_string(),
            ..rbr_formats::profile::DriverProfile::default()
        });
        app.menu.selected_profile = 0;

        // Launch Single Stage under ALICE.
        app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "Maps/track-41_O".to_string(),
            car_sgc: "Cars/XSARA/XSARA.sgc".to_string(),
            condition: "dry".to_string(),
            wet_water_override: None,
            countdown: false,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        assert_eq!(app.rig.as_ref().unwrap().launching_profile_name, "ALICE");

        // 1. S6-SOAK-3: Focus loss while holding KeyA must immediately zero kb_steer_state.
        app.keys_down.insert(winit::keyboard::KeyCode::KeyA);
        for _ in 0..8 {
            let _ = app.input_mgr.poll(&app.keys_down, true, true, false, 0.0, 0.05);
        }
        assert!(app.input_mgr.poll(&app.keys_down, true, true, false, 0.0, 0.05).0.steer > 0.3);
        app.keys_down.clear();
        app.input_mgr.set_window_focused(false);
        app.input_mgr.set_window_focused(true);
        assert!(
            app.input_mgr
                .poll(&app.keys_down, true, true, false, 0.0, 1.0 / 60.0)
                .0
                .steer
                .abs()
                < 1e-6,
            "Focus loss must zero kb_steer_state so regaining focus never leaks full-lock steer"
        );

        // 2. S6-SOAK-6: Mid-stage Voice Pack + Style switch must clear active HUD pacenote &
        //    queued co-driver audio clips cleanly.
        if let Some(rig) = app.rig.as_mut() {
            let mut v = rig.sim.state.clone();
            v.speed_kmh = 72.0;
            let _ = rig
                .session
                .update(&v, &rbr_physics::CarInputs::default(), 0.05);
        }
        let next_voice = if app.menu.voice_packs.len() > 1 {
            app.menu.voice_packs[1].id.clone()
        } else {
            "french/male/alt".to_string()
        };
        app.execute_menu_command_headless(super::MenuCommand::ApplyLiveControls {
            filter: app.menu.input_filter,
            ffb: app.menu.ffb_settings,
            bindings: Box::new(app.menu.bindings.clone()),
            voice_pack: next_voice,
            pacenote_style: "Descriptive".to_string(),
            pacenote_lead_s: 4.5,
            fidelity_mode: super::FidelityMode::AuthenticNgp75,
            hud_config: app.menu.hud_config,
        });
        assert!(
            app.rig
                .as_ref()
                .unwrap()
                .session
                .pacenotes
                .active_note()
                .is_none(),
            "Switching pacenote catalog/style mid-stage must clear stale active HUD pacenote"
        );

        // 3. S6-SOAK-10: Switch active profile to BOB mid-stage; PostStageResultsOverlay for
        //    SingleStage must still attribute the run to launching_profile_name ("ALICE").
        app.menu.selected_profile = 1;
        let sample_res = rbr_gameplay::StageResult {
            raw_time_s: 112.5,
            penalties_s: 0.0,
            total_time_s: 112.5,
            split1_s: None,
            split2_s: None,
            max_speed_kmh: 138.0,
            false_start: false,
            resets_count: 0,
            impact_count: 0,
            tyres_changed: 0,
            fidelity_mode: super::FidelityMode::AuthenticNgp75,
            practice_tainted: false,
        };
        let overlay = app.menu.build_post_stage_results(
            &sample_res,
            "Maps/track-41_O",
            "HARWOOD",
            Some(&app.rig.as_ref().unwrap().launching_profile_name),
        );
        assert!(
            overlay
                .standings_rows
                .iter()
                .any(|(label, _, _)| label.contains("ALICE"))
                && !overlay
                    .standings_rows
                    .iter()
                    .any(|(label, _, _)| label.contains("BOB")),
            "SingleStage results overlay must credit launching_profile_name (ALICE), not switched profile (BOB): {:?}",
            overlay.standings_rows
        );

        // 4. S6-SOAK-8: Alice has an open Service Park campaign AND Hotseat is active ->
        //    in_service_park() must return false so ServicePark music never plays over Hotseat UI.
        app.menu.selected_profile = 0;
        let mut camp = rbr_gameplay::RallyCampaign::from_season_rally(
            &app.menu.season.rallies[0],
            0,
            app.menu.season.rallies.len(),
            0,
            &app.menu.catalog,
            &app.menu.par_times,
            rbr_formats::season::AiDriverRoster::default(),
            "ALICE",
        );
        camp.active_service_park = Some(rbr_gameplay::ServiceParkSession::from_damage(
            app.menu.season.rallies[0].name.clone(),
            0,
            None,
            &rbr_physics::VehicleDamageState::default(),
            45,
            1,
            1,
        ));
        app.menu.active_campaign = Some(camp);
        assert!(app.menu.in_service_park());
        app.menu.active_hotseat = Some(rbr_gameplay::HotseatSession::new_hotseat(
            "Maps/track-41_O".to_string(),
            "HARWOOD".to_string(),
            "dry".to_string(),
            vec!["BOB".to_string(), "CAROL".to_string()],
        ));
        assert!(
            !app.menu.in_service_park(),
            "in_service_park() must be false while Hotseat/RBC UI takes precedence"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn p6_cli_parses_msaa_and_no_bloom_flags_and_rejects_invalid_msaa() {
        let def = super::parse_args_from(["out/rbr_game"]).expect("default args");
        assert_eq!(def.msaa_samples, 4);
        assert!(def.bloom_enabled);

        let custom = super::parse_args_from(["out/rbr_game", "--msaa", "1", "--no-bloom"])
            .expect("custom msaa/bloom args");
        assert_eq!(custom.msaa_samples, 1);
        assert!(!custom.bloom_enabled);

        assert!(
            super::parse_args_from(["out/rbr_game", "--msaa", "2"]).is_err(),
            "--msaa 2 must be rejected cleanly"
        );
    }

    #[test]
    fn p6_async_loading_drive_progress_commit_cancel_and_error_rollback() {
        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.lbs").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_p6_async_load_test_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).expect("mkdir tmp saves");

        let mut cli = super::parse_args_from([
            root.to_str().unwrap(),
            "--no-audio",
            "--msaa",
            "1",
            "--no-bloom",
        ])
        .expect("parse args");
        cli.saves_dir = tmp_saves.clone();
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);
        app.async_loading = true;
        app.renderer = Some(
            rbr_render::Renderer::new_headless_with_config(
                &rbr_render::SceneData::new(),
                rbr_render::RendererConfig {
                    msaa_samples: 1,
                    bloom_enabled: false,
                    ..rbr_render::RendererConfig::default()
                },
            )
            .expect("headless renderer"),
        );

        let car_sgc = app
            .menu
            .catalog
            .cars
            .first()
            .expect("at least one car")
            .sgc_rel_path
            .clone();

        // 1. Async LaunchDrive returns immediately without blocking, reports progress, hits
        //    95% PendingFinalize frame, then commits rig + GPU scene cleanly.
        app.menu.prepare_launch_mode(super::ActiveRunMode::Hotseat);
        app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "Maps/track-41_O".to_string(),
            car_sgc: car_sgc.clone(),
            condition: "dry".to_string(),
            wet_water_override: None,
            countdown: true,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        assert!(
            app.active_load.is_some(),
            "async LaunchDrive must spawn background load instead of blocking"
        );
        assert!(app.rig.is_none(), "rig must not be installed before worker finishes");

        // Non-Escape keypresses during active load must be swallowed safely without exiting or
        // mutating menu state.
        let quit = app.handle_key_input_headless(
            winit::keyboard::KeyCode::Tab,
            winit::event::ElementState::Pressed,
            false,
        );
        assert!(!quit && app.active_load.is_some() && !app.menu.open);

        let mut saw_pending_finalize = false;
        let mut max_progress = 0.0f32;
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while app.active_load.is_some() && std::time::Instant::now() < deadline {
            if let Some(load) = app.active_load.as_ref() {
                let ov = load.to_overlay_state();
                assert!(
                    ov.progress_01 >= max_progress - 1e-4,
                    "progress must be monotonic ({} < {})",
                    ov.progress_01,
                    max_progress
                );
                max_progress = max_progress.max(ov.progress_01);
                if matches!(load.stage, super::AsyncLoadStage::PendingFinalize { .. }) {
                    saw_pending_finalize = true;
                    assert!(!ov.cancellable, "finalizing frame must disable Esc cancel");
                }
            }
            app.update_frame(0.016);
            if app.active_load.is_some() {
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
        }
        assert!(
            app.active_load.is_none(),
            "async stage+car load must complete within deadline"
        );
        assert!(saw_pending_finalize, "must show 95% PendingFinalize frame before GPU commit");
        assert!(max_progress >= 0.94, "expected progress >= 0.94, got {max_progress}");
        assert!(app.rig.is_some(), "driving rig must be installed after async commit");
        assert!(!app.menu.open, "launcher menu must remain closed after successful launch");
        let retained_stage = app.rig.as_ref().unwrap().stage_spec.clone();
        let retained_token = app.rig.as_ref().unwrap().run_attempt_token;
        assert!(retained_token.is_some(), "committed drive must allocate a run attempt token");

        // 2. Async error rollback: launching a nonexistent stage must cancel the staged Campaign
        //    mode, reopen the menu with `LOAD FAILED:`, and preserve the retained rig intact.
        app.menu.prepare_launch_mode(super::ActiveRunMode::RallyCampaign);
        app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "Maps/nonexistent_stage_9999".to_string(),
            car_sgc: car_sgc.clone(),
            condition: "dry".to_string(),
            wet_water_override: None,
            countdown: true,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        assert!(app.active_load.is_some());
        let err_deadline = std::time::Instant::now() + std::time::Duration::from_secs(15);
        while app.active_load.is_some() && std::time::Instant::now() < err_deadline {
            app.update_frame(0.016);
            if app.active_load.is_some() {
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
        }
        assert!(app.active_load.is_none());
        assert!(app.menu.open, "failed async load must reopen launcher menu");
        assert!(
            app.menu
                .status_message
                .as_deref()
                .is_some_and(|s| s.starts_with("LOAD FAILED:")),
            "unexpected failure status: {:?}",
            app.menu.status_message
        );
        assert_eq!(
            app.menu.active_run_mode,
            super::ActiveRunMode::Hotseat,
            "staged RallyCampaign mode must roll back on failed async load"
        );
        assert_eq!(app.rig.as_ref().unwrap().stage_spec, retained_stage);
        assert_eq!(app.rig.as_ref().unwrap().run_attempt_token, retained_token);

        // 3. Cooperative Esc cancellation: pressing Escape while loading cancels immediately,
        //    signals the worker AtomicBool, reopens menu with LOAD CANCELLED, and keeps prior rig.
        app.menu.prepare_launch_mode(super::ActiveRunMode::RallyCampaign);
        app.execute_menu_command_headless(super::MenuCommand::LaunchDrive {
            stage_spec: "Maps/track-41_O".to_string(),
            car_sgc: car_sgc.clone(),
            condition: "dry".to_string(),
            wet_water_override: None,
            countdown: true,
            ghost_replay: None,
            ghost_recording: None,
            setup_override: None,
            initial_damage: None,
        });
        let cancel_flag = std::sync::Arc::clone(&app.active_load.as_ref().unwrap().cancel);
        let quit_esc = app.handle_key_input_headless(
            winit::keyboard::KeyCode::Escape,
            winit::event::ElementState::Pressed,
            false,
        );
        assert!(!quit_esc, "Escape during async load must cancel load, not quit viewer");
        assert!(app.active_load.is_none());
        assert!(
            cancel_flag.load(std::sync::atomic::Ordering::Relaxed),
            "Escape must set cooperative cancel AtomicBool for worker thread"
        );
        assert!(app.menu.open);
        assert_eq!(app.menu.status_message.as_deref(), Some("LOAD CANCELLED"));
        assert_eq!(app.menu.active_run_mode, super::ActiveRunMode::Hotseat);
        assert_eq!(app.rig.as_ref().unwrap().run_attempt_token, retained_token);

        // 4. Async ReplayRecording launch commits ReplayRig cleanly and clears DrivingRig.
        let rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: car_sgc,
                physics_pack: "default".to_string(),
                stage_time_s: 1.0,
                penalties_s: 0.0,
                sample_hz: 60.0,
            },
            frames: vec![rbr_formats::replay::ReplayFrame {
                time_s: 0.0,
                car_origin_phys: [0.0, 0.0, 0.0],
                orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
                speed_kmh: 0.0,
                engine_rpm: 1000.0,
                gear_idx: 2,
                throttle: 0.0,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                surface_id: 0,
                flags: 0,
            }],
        };
        app.execute_menu_command_headless(super::MenuCommand::LaunchReplayRecording {
            recording: Box::new(rec),
            label: "async_test".to_string(),
        });
        assert!(app.active_load.is_some());
        let rpl_deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while app.active_load.is_some() && std::time::Instant::now() < rpl_deadline {
            app.update_frame(0.016);
            if app.active_load.is_some() {
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
        }
        assert!(app.active_load.is_none());
        assert!(app.replay_rig.is_some(), "async replay launch must install ReplayRig");
        assert!(app.rig.is_none(), "async replay launch must clear DrivingRig");

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn p6_turntable_async_debounce_cancel_and_drag_zoom() {
        use std::sync::atomic::Ordering;
        use std::time::{Duration, Instant};

        use rbr_render::{MenuTab, SceneData, TurntableCarKey, TyreKind, car_turntable_rects};
        use winit::event::MouseScrollDelta;
        use winit::keyboard::KeyCode;

        use super::{CarTurntableLoader, TURNTABLE_DEBOUNCE_MS};

        // 1. Deterministic debounce + AtomicBool cancellation + stale generation rejection + cache reuse
        let mut loader = CarTurntableLoader::default();
        let t0 = Instant::now();
        let mut spawned: Vec<(TurntableCarKey, u64, std::sync::Arc<std::sync::atomic::AtomicBool>)> =
            Vec::new();
        let mut senders = Vec::new();

        let key0 = TurntableCarKey {
            sgc_path: "Cars/car0/car0.sgc".to_string(),
            tyre: TyreKind::Tarmac,
        };
        // Initial load has 0 ms debounce -> spawns immediately!
        assert!(
            loader
                .sync_and_poll_with_spawner(Some(key0.clone()), t0, |k, g, c, tx| {
                    spawned.push((k, g, c));
                    senders.push((g, tx));
                })
                .is_none()
        );
        assert_eq!(spawned.len(), 1, "initial car load must trigger at 0 ms debounce");
        let (gen0, tx0) = senders.pop().unwrap();
        tx0.send((gen0, Ok(SceneData::new()))).unwrap();
        let done0 = loader
            .sync_and_poll_with_spawner(Some(key0.clone()), t0 + Duration::from_millis(5), |_, _, _, _| {
                panic!("must not respawn while receiving")
            })
            .expect("car0 must complete");
        assert_eq!(done0.0, key0);

        // Rapidly step across 10 cars within < 120 ms -> debounce must collapse to 0 spawns until idle!
        let mut cur_t = t0 + Duration::from_millis(10);
        for i in 1..=10 {
            let k = TurntableCarKey {
                sgc_path: format!("Cars/car{i}/car{i}.sgc"),
                tyre: TyreKind::Gravel,
            };
            let res = loader.sync_and_poll_with_spawner(Some(k), cur_t, |k, g, c, tx| {
                spawned.push((k, g, c));
                senders.push((g, tx));
            });
            assert!(res.is_none());
            cur_t += Duration::from_millis(10);
        }
        assert_eq!(
            spawned.len(),
            1,
            "rapid 10-car scroll within < 120 ms must not spawn intermediate workers"
        );

        // Once 120 ms passes after car10, exactly 1 worker spawns for car10!
        let key10 = TurntableCarKey {
            sgc_path: "Cars/car10/car10.sgc".to_string(),
            tyre: TyreKind::Gravel,
        };
        cur_t += Duration::from_millis(TURNTABLE_DEBOUNCE_MS + 10);
        let _ = loader.sync_and_poll_with_spawner(Some(key10.clone()), cur_t, |k, g, c, tx| {
            spawned.push((k, g, c));
            senders.push((g, tx));
        });
        assert_eq!(spawned.len(), 2);
        assert_eq!(spawned[1].0, key10);
        let cancel_10 = std::sync::Arc::clone(&spawned[1].2);
        let (gen10, tx10) = senders.pop().unwrap();

        // Switching to car11 while car10 is in flight MUST flip car10's AtomicBool cancel flag!
        let key11 = TurntableCarKey {
            sgc_path: "Cars/car11/car11.sgc".to_string(),
            tyre: TyreKind::Snow,
        };
        cur_t += Duration::from_millis(5);
        let _ = loader.sync_and_poll_with_spawner(Some(key11.clone()), cur_t, |k, g, c, tx| {
            spawned.push((k, g, c));
            senders.push((g, tx));
        });
        assert!(
            cancel_10.load(Ordering::Relaxed),
            "switching desired car must cancel in-flight worker AtomicBool"
        );
        // Even if the stale car10 worker still sends Ok, it must never overwrite car11!
        let _ = tx10.send((gen10, Ok(SceneData::new())));
        cur_t += Duration::from_millis(TURNTABLE_DEBOUNCE_MS + 5);
        let _ = loader.sync_and_poll_with_spawner(Some(key11.clone()), cur_t, |k, g, c, tx| {
            spawned.push((k, g, c));
            senders.push((g, tx));
        });
        assert_eq!(spawned.len(), 3);
        assert_eq!(spawned[2].0, key11);
        let (gen11, tx11) = senders.pop().unwrap();
        // Inject wrong generation first -> must be ignored cleanly!
        tx11.send((gen11.wrapping_add(99), Ok(SceneData::new()))).unwrap();
        assert!(
            loader
                .sync_and_poll_with_spawner(Some(key11.clone()), cur_t + Duration::from_millis(5), |_, _, _, _| {})
                .is_none(),
            "stale generation reply must be ignored"
        );

        // Switching off turntable tab (None) and back to key0 keeps cached loaded_key without respawning!
        let _ = loader.sync_and_poll_with_spawner(None, cur_t + Duration::from_millis(10), |_, _, _, _| {});
        let before_back = spawned.len();
        let _ = loader.sync_and_poll_with_spawner(Some(key0.clone()), cur_t + Duration::from_millis(200), |k, g, c, tx| {
            spawned.push((k, g, c));
            senders.push((g, tx));
        });
        assert_eq!(
            spawned.len(),
            before_back,
            "returning to cached (car, tyre) across tab switch must reuse without respawning"
        );

        // 2. ViewerApp drag/zoom isolation, [H] headlight toggle, and mouse_dragging non-interference
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("Maps/track-10_O.lbs").is_file() {
            return;
        }
        let tmp_saves = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join(format!("../../out/test_turntable_app_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).expect("create test dir under out/");

        let mut cli = test_cli_args(root.clone());
        cli.saves_dir = tmp_saves.clone();
        cli.no_audio = true;
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, None);
        app.menu.open = true;
        app.menu.active_tab = MenuTab::SingleStage;
        let overlay = app.menu.to_overlay_state();
        let rects = car_turntable_rects((app.width, app.height), &overlay)
            .expect("SingleStage turntable rects");

        // Place cursor inside CarPreview viewport and wheel-scroll -> zooms turntable without scrolling cars!
        let prev_car = app.menu.selected_car;
        let prev_zoom = app.turntable_orbit.zoom_factor;
        app.mouse_pos = (
            rects.viewport[0] + rects.viewport[2] * 0.5,
            rects.viewport[1] + rects.viewport[3] * 0.5,
        );
        let list_changed = app.handle_mouse_wheel_headless(MouseScrollDelta::LineDelta(0.0, 2.0), 1.0);
        assert!(!list_changed, "wheel over CarPreview must zoom instead of scrolling list");
        assert_eq!(app.menu.selected_car, prev_car);
        assert!(
            app.turntable_orbit.zoom_factor < prev_zoom,
            "positive wheel scroll must zoom in"
        );

        // Dragging turntable orbits yaw/pitch independently of FreeFly `mouse_dragging` (which resets every frame)
        app.turntable_dragging = true;
        app.turntable_orbit.apply_drag_delta(80.0, 30.0, 2.0);
        let yaw_after_drag = app.turntable_orbit.yaw_rad;
        app.update_frame(0.016);
        assert!(app.turntable_dragging, "update_frame must NOT reset turntable_dragging while menu.open");
        assert!(!app.mouse_dragging);
        assert!(
            (app.turntable_orbit.yaw_rad - yaw_after_drag).abs() < 1e-5,
            "auto-spin must stay paused while dragging"
        );

        // [H] toggles headlights on both SingleStage and Garage!
        assert!(!app.menu.preview_headlights);
        let _ = app.menu.handle_key(KeyCode::KeyH, false);
        assert!(app.menu.preview_headlights);
        app.menu.active_tab = MenuTab::Garage;
        let _ = app.menu.handle_key(KeyCode::KeyH, false);
        assert!(!app.menu.preview_headlights);

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn p6_replay_theater_scrub_drag_camera_pills_frame_step_and_isolation() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let lbs_path = root.join("Maps/track-41_O.lbs");
        let dls_path = root.join("Maps/track-41_O.dls");
        if !lbs_path.is_file() || !dls_path.is_file() {
            return;
        }
        let tmp_saves = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join(format!("../../out/test_replay_theater_app_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).expect("create test dir under out/");

        let dls = rbr_formats::dls::DlsFile::parse(&std::fs::read(&dls_path).unwrap()).unwrap();
        let dl = rbr_gameplay::DrivelineTrack::load_for_stage(&root.join("Maps/track-41_O"));
        let markers = dls.stage_markers();
        let tv_cam =
            rbr_gameplay::TracksideTvCameraController::from_dls_or_driveline(Some(&dls), &dl);

        // Build a 10-second 10 Hz synthetic replay following the real driveline with a 0x40 start
        // respawn at frame 40 (t = 4.0 s) so we exercise TV zone tracking, split markers, & reset re-anchor.
        let mut frames = Vec::new();
        for i in 0..=100usize {
            let t = i as f32 * 0.1;
            let (dist, flags) = if i < 40 {
                (i as f32 * 18.0, 0u8)
            } else if i == 40 {
                (0.0, rbr_formats::replay::REPLAY_FLAG_RESET_TO_START)
            } else {
                ((i - 40) as f32 * 18.0, 0u8)
            };
            let pos = dl
                .sample_at_distance(dist)
                .map_or(glam::Vec3::ZERO, |(p, _)| p);
            frames.push(rbr_formats::replay::ReplayFrame {
                time_s: t,
                car_origin_phys: pos.to_array(),
                orientation_xyzw: glam::Quat::IDENTITY.to_array(),
                speed_kmh: 95.0,
                engine_rpm: 5400.0,
                gear_idx: 4,
                surface_id: 0,
                flags,
                throttle: 0.85,
                brake: 0.0,
                steer: 0.0,
                handbrake: 0.0,
                wheel_steer: [0.0; 4],
                wheel_spin: [0.0; 4],
                wheel_jounce: [0.0; 4],
            });
        }
        let rec = rbr_formats::replay::ReplayRecording {
            header: rbr_formats::replay::ReplayHeader {
                stage_spec: "Maps/track-41_O".to_string(),
                car_path: "Cars/XSARA/XSARA.sgc".to_string(),
                physics_pack: "default".to_string(),
                stage_time_s: 10.0,
                penalties_s: 0.0,
                sample_hz: 10.0,
            },
            frames,
        };
        let timeline = super::analyze_replay_timeline(&rec, &dl, markers.as_ref());
        assert!(
            !timeline.reset_markers.is_empty(),
            "0x40 respawn frame must produce a timeline reset marker"
        );

        let rrig = super::ReplayRig {
            stage_name: "HARWOOD".to_string(),
            player: rbr_gameplay::ReplayPlayer::new(rec, false),
            driveline: dl,
            tv_driveline_proj: None,
            tv_driveline_cursor: rbr_gameplay::ReplayDrivelineCursor::default(),
            tv_cam,
            audio: None,
            surface_db: rbr_physics::SurfaceDatabase::default(),
            prev_replay_time_s: 0.0,
            prev_replay_pos_r: None,
            prev_replay_wheel_spin: [0.0; 4],
            prev_replay_gear: 4,
            gear_shift_timer_s: 0.0,
            weather_preset: rbr_formats::ini::TrackWeatherPreset::default_for(
                rbr_formats::ini::WeatherPresetKind::Clear,
                0.0,
            ),
            night_dusk: 0.0,
            headlights_on: false,
            replay_just_seeked: true,
            show_hud: true,
            dash_mode: super::HudDashMode::Digidash,
            clean_video: false,
            show_restore_pill: false,
            scrub_dragging: false,
            scrub_was_paused: false,
            theater_hovered: None,
            timeline,
            last_tv_frame: None,
            virtual_mirror_enabled: true,
            digidash_layout: std::sync::Arc::new(super::DigidashLayout::default_1280()),
            minidash_layout: std::sync::Arc::new(super::MinidashLayout::default_1280()),
            audio_muted: true,
            cam_mode: super::DriveCameraMode::Chase,
            smooth_cam_eye: glam::Vec3::NAN,
            smooth_cam_target: glam::Vec3::NAN,
        };

        let mut cli = test_cli_args(root.clone());
        cli.saves_dir = tmp_saves.clone();
        cli.no_hud = false;
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, None, Some(rrig));
        app.width = 1280;
        app.height = 720;
        app.menu.open = false;
        app.update_frame(0.05);

        // Helper to find the first pixel hitting a target ReplayTheaterHit via the exact shared hit-test.
        let find_hit_point = |app: &super::ViewerApp, pred: &dyn Fn(super::ReplayTheaterHit) -> bool| {
            let ov = super::build_replay_theater_overlay(app.replay_rig.as_ref().unwrap());
            for y in (620..716).step_by(4) {
                for x in (16..1264).step_by(4) {
                    if let Some(h) =
                        super::replay_theater_hit_test((app.width, app.height), (x as f32, y as f32), &ov)
                        && pred(h)
                    {
                        return Some((x as f32, y as f32));
                    }
                }
            }
            None
        };

        // 1. Speed pill clicks (`0.25x..4x`) without starting FreeFly mouse_dragging.
        for (idx, &expected_speed) in super::REPLAY_SPEED_STEPS.iter().enumerate() {
            let pt = find_hit_point(&app, &|h| h == super::ReplayTheaterHit::Speed(idx))
                .unwrap_or_else(|| panic!("speed pill {idx} not found"));
            app.mouse_pos = pt;
            assert!(app.handle_replay_mouse_press_headless());
            assert!(!app.mouse_dragging);
            assert!(
                (app.replay_rig.as_ref().unwrap().player.speed_scale - expected_speed).abs() < 1e-4
            );
        }

        // 2. Camera pill clicks -> TracksideTv updates `last_tv_frame` & `TV X/Y DLS` zone label!
        let tv_idx = super::DriveCameraMode::TracksideTv.index();
        let tv_pt = find_hit_point(&app, &|h| h == super::ReplayTheaterHit::Camera(tv_idx))
            .expect("TV CAM pill");
        app.mouse_pos = tv_pt;
        assert!(app.handle_replay_mouse_press_headless());
        assert_eq!(app.replay_rig.as_ref().unwrap().cam_mode, super::DriveCameraMode::TracksideTv);
        app.update_frame(0.05);
        let tv_ov = super::build_replay_theater_overlay(app.replay_rig.as_ref().unwrap());
        let zone_lbl = tv_ov.tv_zone_label.expect("TV zone label populated in TracksideTv");
        assert!(zone_lbl.starts_with("TV "), "unexpected tv_zone_label: {zone_lbl}");

        // 3. Frame stepping via Period (`.`) / Comma (`,`) and StepForward / StepBack buttons.
        app.seek_replay_to(1.0);
        app.replay_rig.as_mut().unwrap().player.paused = false;
        let _ = app.handle_key_input_headless(
            winit::keyboard::KeyCode::Period,
            winit::event::ElementState::Pressed,
            false,
        );
        assert!(app.replay_rig.as_ref().unwrap().player.paused);
        assert!(
            (app.replay_rig.as_ref().unwrap().player.time_s - 1.1).abs() < 1e-3,
            "Period must step forward 1 frame (1.0 -> 1.1), got {}",
            app.replay_rig.as_ref().unwrap().player.time_s
        );
        let _ = app.handle_key_input_headless(
            winit::keyboard::KeyCode::Comma,
            winit::event::ElementState::Pressed,
            false,
        );
        assert!(
            (app.replay_rig.as_ref().unwrap().player.time_s - 1.0).abs() < 1e-3,
            "Comma must step backward 1 frame (1.1 -> 1.0)"
        );
        let step_fwd_pt =
            find_hit_point(&app, &|h| h == super::ReplayTheaterHit::StepForward).unwrap();
        app.mouse_pos = step_fwd_pt;
        assert!(app.handle_replay_mouse_press_headless());
        assert!((app.replay_rig.as_ref().unwrap().player.time_s - 1.1).abs() < 1e-3);
        let step_back_pt =
            find_hit_point(&app, &|h| h == super::ReplayTheaterHit::StepBack).unwrap();
        app.mouse_pos = step_back_pt;
        assert!(app.handle_replay_mouse_press_headless());
        assert!((app.replay_rig.as_ref().unwrap().player.time_s - 1.0).abs() < 1e-3);

        // 4. Continuous scrub drag: auto-pauses while dragging, updates across 0x40 respawn even
        //    when cursor drifts vertically above the bar, suppresses REPLAY PAUSED banner while
        //    dragging, and restores playing state on release!
        app.replay_rig.as_mut().unwrap().player.paused = false;
        let tl_pt = find_hit_point(&app, &|h| matches!(h, super::ReplayTheaterHit::TimelineScrub(_)))
            .expect("timeline hit point");
        app.mouse_pos = tl_pt;
        assert!(app.handle_replay_mouse_press_headless());
        assert!(app.replay_rig.as_ref().unwrap().scrub_dragging);
        assert!(app.replay_rig.as_ref().unwrap().player.paused);
        assert!(!app.mouse_dragging);
        // Banner suppressed while actively scrubbing.
        let scrub_pose = app.replay_rig.as_ref().unwrap().player.sample_at(2.0).unwrap();
        assert!(
            super::build_replay_hud_state(app.replay_rig.as_ref().unwrap(), &scrub_pose)
                .banner
                .is_none()
        );
        // Drag far right & high up (`y = 120.0`, outside bar) -> clamps cleanly to end (`10.0 s`)!
        assert!(app.handle_replay_mouse_move_headless(1200.0, 120.0));
        assert!((app.replay_rig.as_ref().unwrap().player.time_s - 10.0).abs() < 1e-3);
        // Drag past 0x40 respawn back to mid-track (`x ~ 350`) and re-anchor TV camera.
        assert!(app.handle_replay_mouse_move_headless(350.0, 400.0));
        app.update_frame(0.05);
        assert!(app.replay_rig.as_ref().unwrap().tv_driveline_proj.is_some());
        // Release restores unpaused state!
        app.handle_replay_mouse_release_headless();
        assert!(!app.replay_rig.as_ref().unwrap().scrub_dragging);
        assert!(!app.replay_rig.as_ref().unwrap().player.paused);

        // 5. Bidirectional FreeFly isolation:
        //    - Active FreeFly `mouse_dragging = true` crossing the bar must NOT hijack into scrub!
        let free_idx = super::DriveCameraMode::FreeFly.index();
        let free_pt = find_hit_point(&app, &|h| h == super::ReplayTheaterHit::Camera(free_idx)).unwrap();
        app.mouse_pos = free_pt;
        assert!(app.handle_replay_mouse_press_headless());
        assert_eq!(app.replay_rig.as_ref().unwrap().cam_mode, super::DriveCameraMode::FreeFly);
        let t_before_free_drag = app.replay_rig.as_ref().unwrap().player.time_s;
        app.mouse_dragging = true;
        assert!(
            !app.handle_replay_mouse_move_headless(tl_pt.0, tl_pt.1),
            "FreeFly orbit drag across bar must not be intercepted by Replay Theater"
        );
        assert!(!app.replay_rig.as_ref().unwrap().scrub_dragging);
        assert!((app.replay_rig.as_ref().unwrap().player.time_s - t_before_free_drag).abs() < 1e-4);
        app.mouse_dragging = false;

        // 6. Focus loss, menu.open, and pause_menu_open abort scrub drag and block theater clicks.
        app.mouse_pos = tl_pt;
        assert!(app.handle_replay_mouse_press_headless());
        assert!(app.replay_rig.as_ref().unwrap().scrub_dragging);
        app.handle_window_focus_headless(false);
        assert!(!app.replay_rig.as_ref().unwrap().scrub_dragging);
        assert!(!app.replay_rig.as_ref().unwrap().player.paused);

        app.menu.open = true;
        app.mouse_pos = step_fwd_pt;
        assert!(!app.handle_replay_mouse_press_headless());
        app.menu.open = false;

        app.pause_menu_open = true;
        app.mouse_pos = step_fwd_pt;
        assert!(!app.handle_replay_mouse_press_headless());
        app.pause_menu_open = false;

        // 7. `[U]` Clean-Video toggle: hides 2D virtual mirror in Cockpit while preserving physical
        //    cockpit mirror RTT, reveals bottom-right restore pill on cursor hover in bottom band,
        //    and clicking restore pill exits Clean-Video cleanly!
        app.set_replay_camera(super::DriveCameraMode::Cockpit);
        let _ = app.handle_key_input_headless(
            winit::keyboard::KeyCode::KeyU,
            winit::event::ElementState::Pressed,
            false,
        );
        assert!(app.replay_rig.as_ref().unwrap().clean_video);
        let (rtt_clean, virt_clean) = super::resolve_rearview_mirror_flags(
            super::DriveCameraMode::Cockpit,
            app.replay_rig.as_ref().unwrap().virtual_mirror_enabled
                && !app.replay_rig.as_ref().unwrap().clean_video,
        );
        assert!(rtt_clean, "3D physical cockpit mirror RTT must stay live in Clean-Video");
        assert!(!virt_clean, "2D HUD virtual mirror must be hidden in Clean-Video");

        // Moving cursor into top half keeps restore pill hidden; bottom band reveals it.
        let _ = app.handle_replay_mouse_move_headless(640.0, 200.0);
        assert!(!app.replay_rig.as_ref().unwrap().show_restore_pill);
        let _ = app.handle_replay_mouse_move_headless(1210.0, 692.0);
        assert!(app.replay_rig.as_ref().unwrap().show_restore_pill);
        assert!(app.handle_replay_mouse_press_headless());
        assert!(
            !app.replay_rig.as_ref().unwrap().clean_video,
            "clicking bottom-right restore pill must exit Clean-Video mode"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn p6_bstrings_live_locale_switch_persistence_row14_and_school_medals() {
        use rbr_formats::locale::{LocaleCode, LocaleStringTable};
        use rbr_gameplay::{BannerKind, SchoolMedal, StageBanner, StageResult};

        let real_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !real_root.join("strings.rbz").is_file() {
            return;
        }
        let tmp_base = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join(format!("../../out/test_bstrings_locale_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_base);
        let tmp_game = tmp_base.join("game");
        let tmp_saves = tmp_base.join("saves");
        std::fs::create_dir_all(tmp_game.join("Strings")).unwrap();
        std::fs::create_dir_all(&tmp_saves).unwrap();
        std::fs::copy(real_root.join("strings.rbz"), tmp_game.join("strings.rbz")).unwrap();
        let cyr_locf = LocaleStringTable::encode_locf(&[
            ("QUICK_RALLY", "БЫСТРОЕ РАЛЛИ"),
            ("RALLY_SEASON", "СЕЗОН РАЛЛИ"),
            ("RALLY_SCHOOL", "ШКОЛА РАЛЛИ"),
            ("CAR_TUNE", "НАСТРОЙКА АВТО"),
            ("INPUT", "УПРАВЛЕНИЕ"),
            ("REPLAYS", "ПОВТОРЫ"),
            ("LANGUAGE", "ЯЗЫК ИНТЕРФЕЙСА"),
            ("PAUSE", "ПАУЗА"),
            ("PAUSED", "ПАУЗА"),
            ("PC_L_PLAY", "ИГРАТЬ"),
            ("HIDE_INFO", "СКРЫТЬ"),
            ("CAMERA", "КАМЕРА"),
            ("RESUME", "ПРОДОЛЖИТЬ"),
            ("RESTART", "ПОВТОРИТЬ"),
            ("HELPCALL", "ПОМОЩЬ"),
            ("EXIT2MM", "ГЛАВНОЕ МЕНЮ"),
            ("RETIRE", "СОЙТИ"),
            ("HT_STAGE_RES", "РЕЗУЛЬТАТЫ СУ"),
            ("SPLT_TMS", "СЕКТОРА"),
            ("SPLIT_1", "СЕКТОР 1"),
            ("SPLIT_2", "СЕКТОР 2"),
            ("FSTART", "ФАЛЬСТАРТ"),
            ("RSM_FINISH", "ФИНИШ"),
            ("BRK_T_GRAVEL", "ТОРМОЖЕНИЕ НА ГРАВИИ"),
            ("B3SI", "Остановите автомобиль в зоне торможения."),
            ("B3INSTR", "Разгонитесь по гравию и остановитесь точно в створе ворот."),
            ("GOLD", "ЗОЛОТО"),
        ]);
        std::fs::write(tmp_game.join("Strings/bstrings.rus"), &cyr_locf).unwrap();

        let mut menu = super::LauncherMenu::new(
            &tmp_game,
            tmp_saves.clone(),
            None,
            None,
            "dry",
            true,
            true,
        );
        assert_eq!(menu.locale_code, LocaleCode::Eng);
        assert_eq!(menu.build_ui_locale_labels(), rbr_render::UiLocaleLabels::default());

        // Award Gold medal + best_time_s on B3 BEFORE switching locales.
        let b3_idx = menu
            .school
            .lessons
            .iter()
            .position(|l| l.code == "B3")
            .expect("B3 lesson");
        menu.school.lessons[b3_idx].record_graded_attempt(7.42, SchoolMedal::Gold);
        assert_eq!(menu.school.lessons[b3_idx].medal, SchoolMedal::Gold);
        assert_eq!(menu.school.lessons[b3_idx].best_time_s, Some(7.42));

        // Cycle Controls Row 14 via keyboard: Eng -> Cze -> Fre -> Ger -> Ita -> Pol -> Rus.
        menu.active_tab = super::MenuTab::Controls;
        menu.selected_control_row = super::CONTROL_ROW_LANGUAGE;
        let cmd1 = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, true);
        assert!(matches!(cmd1, super::MenuCommand::ApplyLiveControls { .. }));
        assert!(menu.open, "cycling Row 14 language must NOT close menu");
        assert_eq!(menu.locale_code, LocaleCode::Cze);
        let cze_labels = menu.build_ui_locale_labels();
        assert_ne!(cze_labels.tabs[0], "[1] SINGLE STAGE");
        assert!(
            menu.school.lessons[b3_idx].title != "Gravel Braking",
            "B3 title must localize in Czech, got {}",
            menu.school.lessons[b3_idx].title
        );
        assert!(
            menu.school.lessons.iter().any(|l| l.short_instruction.contains("Vyzkoušej")),
            "normalized Czech Vyzkoušej copy must be live in Rally School"
        );
        assert_eq!(menu.school.lessons[b3_idx].medal, SchoolMedal::Gold);
        assert_eq!(menu.school.lessons[b3_idx].best_time_s, Some(7.42));

        let _ = menu.handle_key(winit::keyboard::KeyCode::Enter, true);
        assert!(menu.open);
        assert_eq!(menu.locale_code, LocaleCode::Fre);
        let _ = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, true); // Ger
        assert_eq!(menu.locale_code, LocaleCode::Ger);
        let _ = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, true); // Ita
        let _ = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, true); // Pol
        let _ = menu.handle_key(winit::keyboard::KeyCode::ArrowRight, true); // Rus
        assert_eq!(menu.locale_code, LocaleCode::Rus);

        assert_eq!(menu.school.lessons[b3_idx].title, "ТОРМОЖЕНИЕ НА ГРАВИИ");
        assert_eq!(menu.school.lessons[b3_idx].medal, SchoolMedal::Gold);
        assert_eq!(menu.school.lessons[b3_idx].best_time_s, Some(7.42));
        let rus_ui = menu.build_ui_locale_labels();
        assert_eq!(rus_ui.tabs[0], "[1] БЫСТРОЕ РАЛЛИ");
        assert_eq!(rus_ui.tabs[4], "[5] УПРАВЛЕНИЕ");
        assert_eq!(rus_ui.pause_header, "ПАУЗА");
        let rus_rt = menu.build_replay_theater_labels();
        assert_eq!(rus_rt.play, "ИГРАТЬ");
        assert_eq!(rus_rt.pause, "ПАУЗА");
        assert_eq!(rus_rt.clean_hide, "СКРЫТЬ [U]");
        assert_eq!(rus_rt.camera_prefix, "КАМЕРА");
        let pause_items = menu.build_pause_menu_items(10.0);
        assert_eq!(pause_items[0], "ПРОДОЛЖИТЬ");
        assert_eq!(pause_items[2], "ПОМОЩЬ (+10S)");
        let res = StageResult {
            raw_time_s: 120.0,
            penalties_s: 10.0,
            total_time_s: 130.0,
            split1_s: Some(40.0),
            split2_s: Some(80.0),
            false_start: false,
            resets_count: 0,
            tyres_changed: 0,
            max_speed_kmh: 162.0,
            impact_count: 0,
            fidelity_mode: super::FidelityMode::AuthenticNgp75,
            practice_tainted: false,
        };
        let post_res = menu.build_post_stage_results(&res, "Maps/track-41_O", "Harwood", None);
        assert_eq!(post_res.title, "РЕЗУЛЬТАТЫ СУ");
        for (raw_title, expected) in [
            ("FALSE START!", "ФАЛЬСТАРТ"),
            ("SPLIT 1", "СЕКТОР 1"),
            ("STAGE FINISH", "ФИНИШ"),
            ("CALL FOR HELP", "ПОМОЩЬ"),
        ] {
            let b = menu.localize_stage_banner(&StageBanner {
                title: raw_title.to_string(),
                subtitle: String::new(),
                kind: BannerKind::Warning,
                remaining_s: 2.0,
            });
            assert_eq!(b.title, expected);
        }

        // `[R]` reset in Controls must preserve active `LocaleCode::Rus` in `controls.ini`!
        let _ = menu.handle_key(winit::keyboard::KeyCode::KeyR, true);
        assert_eq!(menu.locale_code, LocaleCode::Rus);

        let reloaded = super::LauncherMenu::new(
            &tmp_game,
            tmp_saves.clone(),
            None,
            None,
            "dry",
            true,
            true,
        );
        assert_eq!(reloaded.locale_code, LocaleCode::Rus);
        assert_eq!(reloaded.build_ui_locale_labels().tabs[0], "[1] БЫСТРОЕ РАЛЛИ");

        let _ = std::fs::remove_dir_all(&tmp_base);
    }

    #[test]
    fn p6_bstrings_czech_and_cyrillic_russian_gpu_visual_renders() {
        use rbr_formats::locale::{LocaleCode, LocaleStringTable};

        let real_root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !real_root.join("strings.rbz").is_file() {
            return;
        }
        let tmp_base = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join(format!("../../out/test_bstrings_gpu_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_base);
        let tmp_game = tmp_base.join("game");
        let tmp_saves = tmp_base.join("saves");
        std::fs::create_dir_all(tmp_game.join("Strings")).unwrap();
        std::fs::create_dir_all(&tmp_saves).unwrap();
        std::fs::copy(real_root.join("strings.rbz"), tmp_game.join("strings.rbz")).unwrap();
        let cyr_locf = LocaleStringTable::encode_locf(&[
            ("QUICK_RALLY", "БЫСТРОЕ РАЛЛИ"),
            ("RALLY_SEASON", "СЕЗОН РАЛЛИ"),
            ("RALLY_SCHOOL", "ШКОЛА РАЛЛИ"),
            ("CAR_TUNE", "НАСТРОЙКА АВТО"),
            ("INPUT", "УПРАВЛЕНИЕ"),
            ("REPLAYS", "ПОВТОРЫ"),
            ("LANGUAGE", "ЯЗЫК ИНТЕРФЕЙСА"),
            ("FILT_SETT", "ФИЛЬТРЫ, FFB И КЛАВИШИ"),
            ("FRCFEEDBK", "ОБРАТНАЯ СВЯЗЬ (FFB)"),
            ("F_SPDFADE", "ЗАТУХАНИЕ ПО СКОРОСТИ"),
            ("INVERSE", "ИНВЕРСИЯ"),
            ("PACENOTES", "СТЕНОГРАММА"),
            ("DRIVER_PROFILE", "ПРОФИЛЬ ПИЛОТА"),
            ("THROTTLE", "ГАЗ"),
            ("BRAKE", "ТОРМОЗ"),
            ("HANDBRAKE", "РУЧНОЙ ТОРМОЗ"),
            ("STEERING", "РУЛЬ"),
            ("LEFT", "ВЛЕВО"),
            ("RIGHT", "ВПРАВО"),
            ("CLUTCH", "СЦЕПЛЕНИЕ"),
            ("GEARUP", "ПЕРЕДАЧА ВВЕРХ"),
            ("GEARDWN", "ПЕРЕДАЧА ВНИЗ"),
            ("IGNITION", "ЗАЖИГАНИЕ"),
            ("CH_CAM", "СМЕНА КАМЕРЫ"),
            ("HELPCALL", "ВЫЗОВ ПОМОЩИ"),
            ("TARMAC", "АСФАЛЬТ"),
            ("GRAVEL", "ГРАВИЙ"),
            ("SNOW", "СНЕГ"),
            ("ON", "ВКЛ"),
            ("OFF", "ВЫКЛ"),
            ("SP", "СЕРВИС"),
        ]);
        std::fs::write(tmp_game.join("Strings/bstrings.rus"), &cyr_locf).unwrap();

        let scene = rbr_render::SceneData::default();
        let mut renderer = rbr_render::Renderer::new_headless(&scene).expect("headless renderer");
        let cam = rbr_render::Camera::look_at(
            glam::Vec3::new(0.0, 2.0, 5.0),
            glam::Vec3::ZERO,
            45.0,
        );

        let mut menu = super::LauncherMenu::new(
            &tmp_game,
            tmp_saves.clone(),
            None,
            None,
            "dry",
            true,
            true,
        );
        menu.active_tab = super::MenuTab::School;
        menu.selected_lesson = 14; // A10 — displays Czech `Vyzkoušej` + `Žádné`!

        renderer.set_ui_locale(menu.build_ui_locale_labels());
        renderer.set_menu(Some(menu.to_overlay_state()));
        let eng_rgba = renderer.render_to_rgba8(1280, 720, &cam).expect("render eng");

        menu.set_locale(LocaleCode::Cze);
        renderer.set_ui_locale(menu.build_ui_locale_labels());
        renderer.set_menu(Some(menu.to_overlay_state()));
        let cze_rgba = renderer.render_to_rgba8(1280, 720, &cam).expect("render cze");
        let renders_dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/renders");
        rbr_render::save_png(renders_dir.join("p6_locale_cze_1280.png"), 1280, 720, &cze_rgba)
            .expect("save p6_locale_cze_1280.png");

        let cze_diff: usize = cze_rgba
            .as_chunks::<4>()
            .0
            .iter()
            .zip(eng_rgba.as_chunks::<4>().0.iter())
            .filter(|(a, b)| a[0] != b[0] || a[1] != b[1] || a[2] != b[2])
            .count();
        assert!(cze_diff > 10_000, "Czech render must visibly differ from English ({cze_diff} px)");

        menu.active_tab = super::MenuTab::Controls;
        menu.selected_control_row = super::CONTROL_ROW_LANGUAGE;
        menu.set_locale(LocaleCode::Rus);
        renderer.set_ui_locale(menu.build_ui_locale_labels());
        renderer.set_menu(Some(menu.to_overlay_state()));
        let rus_rgba = renderer.render_to_rgba8(1280, 720, &cam).expect("render rus");
        rbr_render::save_png(renders_dir.join("p6_locale_rus_1280.png"), 1280, 720, &rus_rgba)
            .expect("save p6_locale_rus_1280.png");

        let mut cyr_midtone_aa = 0usize;
        for y in 72..580usize {
            for x in 48..1232usize {
                let o = (y * 1280 + x) * 4;
                let lum = (u32::from(rus_rgba[o]) + u32::from(rus_rgba[o + 1]) + u32::from(rus_rgba[o + 2])) / 3;
                if (70..=210).contains(&lum) {
                    cyr_midtone_aa += 1;
                }
            }
        }
        assert!(
            cyr_midtone_aa > 5_000,
            "expected smooth anti-aliased Cyrillic SDF typography edges, got {cyr_midtone_aa}"
        );

        let _ = std::fs::remove_dir_all(&tmp_base);
    }

    #[test]
    fn p6_pacenote_editor_e2e_crud_persistence_isolation_and_locale() {
        use rbr_formats::locale::LocaleCode;
        use rbr_formats::pacenote::{StagePaceNoteOverrides, flags as pn_flags};
        use rbr_render::{PaceNoteEditorHit, PaceNoteEditorModifier};
        use winit::event::{ElementState, MouseScrollDelta};
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.lbs").is_file() || !root.join("Cars/XSARA/XSARA.sgc").is_file()
        {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_p6_pacenote_editor_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).unwrap();

        let mut cli = test_cli_args(root.clone());
        cli.saves_dir = tmp_saves.clone();
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = false; // also verify Countdown freeze/resume!
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build Harwood rig");
        let rig = rig.expect("rig present");
        let orig_default_count = rig.session.pacenotes.default_notes().len();
        assert!(orig_default_count >= 20);

        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli.clone(), Some(rig), None);
        assert!(app.is_driving_controls_active());

        // 1. Open via `[O]` during Countdown -> freezes countdown clock and car pose!
        assert!(!app.handle_key_input_headless(KeyCode::KeyO, ElementState::Pressed, false));
        assert!(app.pacenote_editor.is_some());
        assert!(!app.is_driving_controls_active());
        let countdown_before = match app.rig.as_ref().unwrap().session.phase {
            super::StagePhase::Countdown { remaining_s } => remaining_s,
            _ => panic!("expected Countdown phase"),
        };
        let pos_before = app.rig.as_ref().unwrap().sim.state.cog_pos_phys;
        // Driving keys (`KeyW`, `KeyR`, `KeyF`) and mouse clicks/drags must be fully isolated while open.
        assert!(!app.handle_key_input_headless(KeyCode::KeyW, ElementState::Pressed, false));
        assert!(!app.handle_key_input_headless(KeyCode::KeyR, ElementState::Pressed, false));
        assert!(!app.handle_key_input_headless(KeyCode::KeyF, ElementState::Pressed, false));
        assert!(app.handle_pacenote_editor_mouse_press_headless(640.0, 360.0));
        assert!(!app.mouse_dragging);
        app.update_frame(0.05);
        app.update_frame(0.05);
        let countdown_after = match app.rig.as_ref().unwrap().session.phase {
            super::StagePhase::Countdown { remaining_s } => remaining_s,
            _ => panic!("expected Countdown phase preserved"),
        };
        assert!(
            (countdown_after - countdown_before).abs() < 1e-6,
            "countdown timer must freeze while Pacenote Editor is open"
        );
        assert_eq!(app.rig.as_ref().unwrap().sim.state.cog_pos_phys, pos_before);

        // Close via `[Esc]`, then re-open via Pause Menu `PAUSE_IDX_PACENOTE_EDITOR` (3).
        assert!(!app.handle_key_input_headless(KeyCode::Escape, ElementState::Pressed, false));
        assert!(app.pacenote_editor.is_none());
        assert!(app.is_driving_controls_active());

        app.pause_menu_open = true;
        assert!(!app.activate_pause_menu_choice_headless(super::PAUSE_IDX_PACENOTE_EDITOR));
        assert!(!app.pause_menu_open);
        assert!(app.pacenote_editor.is_some());

        // 2. Wheel scroll + category/call cycle + distance nudge tracking sorted index.
        let sel0 = app.pacenote_editor.as_ref().unwrap().selected_row;
        assert!(app.handle_pacenote_editor_mouse_wheel_headless(
            MouseScrollDelta::LineDelta(0.0, -2.0),
            1.0
        ));
        assert_eq!(
            app.pacenote_editor.as_ref().unwrap().selected_row,
            (sel0 + 2).min(orig_default_count - 1)
        );
        let cur_row = app.pacenote_editor.as_ref().unwrap().selected_row;
        let orig_id = app.rig.as_ref().unwrap().session.pacenotes.notes()[cur_row].note_id;
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::NextCategory);
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::PrevCategory);
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::NextCall);
        let new_id = app.rig.as_ref().unwrap().session.pacenotes.notes()[cur_row].note_id;
        assert_ne!(new_id, orig_id, "NextCall must change selected note_id");
        assert!(app.pacenote_editor.as_ref().unwrap().dirty);

        // Toggle opposite modifiers (DontCut -> Cut clears DontCut) and NO_LINK (`KeyL`).
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::ToggleModifier(PaceNoteEditorModifier::DontCut));
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::ToggleModifier(PaceNoteEditorModifier::Cut));
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::ToggleNoLink);
        let edited_flags = app.rig.as_ref().unwrap().session.pacenotes.notes()[cur_row].flags;
        assert_eq!(edited_flags & pn_flags::DONT_CUT, 0);
        assert_ne!(edited_flags & pn_flags::CUT, 0);
        assert_ne!(edited_flags & pn_flags::NO_LINK, 0);

        // Nudge distance +10m twice and verify selection tracks moved sorted position.
        let before_dist = app.rig.as_ref().unwrap().session.pacenotes.notes()[cur_row].distance_m;
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::NudgeDistance(10));
        let tracked_idx = app.pacenote_editor.as_ref().unwrap().selected_row;
        let after_dist = app.rig.as_ref().unwrap().session.pacenotes.notes()[tracked_idx].distance_m;
        assert!((after_dist - (before_dist + 10.0)).abs() < 0.05);

        // Add @ Car, Audition (`Space`), Delete, then Add @ Car again so count = orig + 1.
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::AddAtCar);
        assert_eq!(app.rig.as_ref().unwrap().session.pacenotes.note_count(), orig_default_count + 1);
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::Audition);
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::DeleteSelected);
        assert_eq!(app.rig.as_ref().unwrap().session.pacenotes.note_count(), orig_default_count);
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::AddAtCar);
        let added_idx = app.pacenote_editor.as_ref().unwrap().selected_row;
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::SnapToCar);
        assert_eq!(app.rig.as_ref().unwrap().session.pacenotes.note_count(), orig_default_count + 1);

        // Focused(false) preserves unsaved edits while clearing hover & keys_down.
        app.pacenote_editor.as_mut().unwrap().hovered = Some(PaceNoteEditorHit::SaveOverrides);
        app.handle_window_focus_headless(false);
        assert!(app.pacenote_editor.as_ref().unwrap().dirty);
        assert!(app.pacenote_editor.as_ref().unwrap().hovered.is_none());
        app.handle_window_focus_headless(true);

        // 3. Save Overrides -> persists under saves_dir/pacenotes/ -> survives `[R]` Restart AND fresh stage load!
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::SaveOverrides);
        assert!(!app.pacenote_editor.as_ref().unwrap().dirty);
        assert!(app.pacenote_editor.as_ref().unwrap().has_saved_override);
        let ov_path = StagePaceNoteOverrides::override_path(&tmp_saves, "Maps/track-41_O");
        assert!(ov_path.is_file(), "override file must exist under saves_dir/pacenotes/");
        let _ = added_idx;

        // `[R]` full stage restart closes editor and preserves saved overrides in live scheduler.
        app.trigger_full_restart();
        assert!(app.pacenote_editor.is_none());
        assert_eq!(
            app.rig.as_ref().unwrap().session.pacenotes.note_count(),
            orig_default_count + 1
        );

        // Fresh stage load via `build_scene_and_rig` automatically loads saved overrides!
        let (_scene2, rig2) = super::build_scene_and_rig(&cli, None).expect("reload Harwood rig");
        let rig2 = rig2.expect("reloaded rig");
        assert_eq!(
            rig2.session.pacenotes.note_count(),
            orig_default_count + 1,
            "fresh stage load must apply saved StagePaceNoteOverrides"
        );
        assert_eq!(
            rig2.session.pacenotes.default_notes().len(),
            orig_default_count,
            "fresh stage load must preserve immutable default_notes"
        );

        // 4. Two-step Reset to Default restores default_notes() and deletes override file!
        assert!(app.open_pacenote_editor());
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::ResetDefault);
        assert!(
            app.pacenote_editor.as_ref().unwrap().confirm_reset,
            "first Reset click must arm two-step confirmation"
        );
        assert!(ov_path.is_file());
        app.apply_pacenote_editor_hit(PaceNoteEditorHit::ResetDefault);
        assert!(!app.pacenote_editor.as_ref().unwrap().confirm_reset);
        assert!(!app.pacenote_editor.as_ref().unwrap().has_saved_override);
        assert_eq!(
            app.rig.as_ref().unwrap().session.pacenotes.note_count(),
            orig_default_count
        );
        assert!(!ov_path.is_file(), "confirmed Reset must delete saved override file");
        app.close_pacenote_editor();

        // 5. Replay mode `[O]` isolation: no-op when only replay_rig is active.
        app.rig = None;
        assert!(!app.handle_key_input_headless(KeyCode::KeyO, ElementState::Pressed, false));
        assert!(app.pacenote_editor.is_none());

        // 6. Localized labels & 10-item Pause Menu across Eng / Cze / Ger.
        let eng_pause = app.menu.build_pause_menu_items(10.0);
        assert_eq!(eng_pause.len(), 10);
        assert!(eng_pause[super::PAUSE_IDX_PACENOTE_EDITOR].contains("[O]"));
        app.menu.set_locale(LocaleCode::Cze);
        let cze_labels = app.menu.build_pacenote_editor_labels();
        assert_ne!(cze_labels, rbr_render::PaceNoteEditorLabels::default());
        let cze_pause = app.menu.build_pause_menu_items(20.0);
        assert_eq!(cze_pause.len(), 10);
        assert!(cze_pause[super::PAUSE_IDX_PACENOTE_EDITOR].contains("[O]"));
        assert_ne!(cze_pause[super::PAUSE_IDX_PACENOTE_EDITOR], eng_pause[super::PAUSE_IDX_PACENOTE_EDITOR]);
        app.menu.set_locale(LocaleCode::Ger);
        let ger_labels = app.menu.build_pacenote_editor_labels();
        assert_ne!(ger_labels, rbr_render::PaceNoteEditorLabels::default());
        assert_ne!(ger_labels, cze_labels);

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn p6_stage_b_fidelity_controls_persistence_and_live_propagation() {
        use rbr_formats::locale::LocaleCode;
        use rbr_gameplay::FidelityMode;
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_p6_fidelity_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).unwrap();

        // 1. Legacy & corrupt controls.ini default cleanly to AuthenticNgp75.
        std::fs::write(
            tmp_saves.join("controls.ini"),
            "[UI]\nlanguage = cze\n[FIDELITY]\nmode = totally_invalid\n",
        )
        .unwrap();
        let mut menu = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-41_O"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            false,
            true,
        );
        assert_eq!(menu.locale_code, LocaleCode::Cze);
        assert_eq!(menu.fidelity_mode, FidelityMode::AuthenticNgp75);

        // 2. Toggle row CONTROL_ROW_FIDELITY_MODE (15) via ArrowRight + Enter (must NOT close menu)
        //    and verify auto-save to controls.ini + round-trip reload.
        menu.active_tab = super::MenuTab::Controls;
        menu.selected_control_row = super::CONTROL_ROW_FIDELITY_MODE;
        let cmd1 = menu.handle_key(KeyCode::ArrowRight, true);
        assert!(menu.open);
        assert_eq!(menu.fidelity_mode, FidelityMode::StageBEnhanced);
        assert!(matches!(
            cmd1,
            super::MenuCommand::ApplyLiveControls {
                fidelity_mode: FidelityMode::StageBEnhanced,
                ..
            }
        ));
        let reloaded = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-41_O"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            false,
            true,
        );
        assert_eq!(reloaded.fidelity_mode, FidelityMode::StageBEnhanced);
        assert_eq!(reloaded.locale_code, LocaleCode::Cze);

        // 3. [R] Reset restores AuthenticNgp75 while preserving non-English locale_code (Cze).
        let _ = menu.handle_key(KeyCode::KeyR, true);
        assert_eq!(menu.fidelity_mode, FidelityMode::AuthenticNgp75);
        assert_eq!(menu.locale_code, LocaleCode::Cze);

        // 4. Live propagation through ViewerApp Pause -> Controls -> toggle row 15 -> live rig,
        //    and clean StageBEnhanced finish STILL records PB while showing STAGE B badge!
        let mut cli = test_cli_args(root.clone());
        cli.saves_dir = tmp_saves.clone();
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build Harwood rig");
        let rig = rig.expect("rig present");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, Some(rig), None);
        assert_eq!(
            app.rig.as_ref().unwrap().session.fidelity_mode,
            FidelityMode::AuthenticNgp75
        );
        // Pause -> Controls -> row 15 -> Enter toggles to StageBEnhanced live.
        app.pause_menu_open = true;
        assert!(!app.activate_pause_menu_choice_headless(super::PAUSE_IDX_CONTROLS));
        assert!(app.menu.open);
        assert_eq!(app.menu.active_tab, super::MenuTab::Controls);
        app.menu.selected_control_row = super::CONTROL_ROW_FIDELITY_MODE;
        let cmd = app.menu.handle_key(KeyCode::Enter, true);
        assert!(app.menu.open, "toggling fidelity row must keep Controls open");
        app.execute_menu_command_headless(cmd);
        assert_eq!(
            app.rig.as_ref().unwrap().session.fidelity_mode,
            FidelityMode::StageBEnhanced
        );
        app.menu.open = false;

        // Drive 1 frame in StageBEnhanced -> latches provenance; finish -> records PB + STAGE B badge!
        app.update_frame(0.016);
        assert!(app.rig.as_ref().unwrap().session.stage_b_active_during_run);
        let hud = super::build_hud_state_localized(
            app.rig.as_ref().unwrap(),
            None,
            None,
            None,
            &app.menu.bindings,
            Some(&app.menu),
        );
        assert_eq!(hud.fidelity_mode, FidelityMode::StageBEnhanced);

        {
            let r = app.rig.as_mut().unwrap();
            r.session.race_time_s = 128.4;
            assert!(r.session.finish_now().is_some());
        }
        app.update_frame(0.016);
        assert!(
            app.menu.records.get("Maps/track-41_O").is_some(),
            "clean StageBEnhanced finish must still record offline PB"
        );
        let res = match &app.rig.as_ref().unwrap().session.phase {
            super::StagePhase::Finished(r) => r.clone(),
            _ => panic!("expected Finished"),
        };
        assert_eq!(res.fidelity_mode, FidelityMode::StageBEnhanced);
        assert!(!res.practice_tainted);
        let overlay = app
            .menu
            .build_post_stage_results(&res, "Maps/track-41_O", "HARWOOD", None);
        assert!(
            overlay.mode_badges.iter().any(|(b, _)| b == "STAGE B"),
            "StageBEnhanced results must show STAGE B badge: {:?}",
            overlay.mode_badges
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn p6_practice_rewind_checkpoint_sector_jump_and_pb_isolation() {
        use rbr_gameplay::PracticeSector;
        use winit::event::ElementState;
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.join("Maps/track-41_O.col").is_file() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_p6_practice_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).unwrap();

        let mut cli = test_cli_args(root.clone());
        cli.saves_dir = tmp_saves.clone();
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build Harwood rig");
        let rig = rig.expect("rig present");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, Some(rig), None);

        // 1. Drive 1.2 s forward (accumulating rewind buffer snapshots), drop custom checkpoint `[`
        //    (must NOT taint run), then drive 5.0 s more and trigger Quick Rewind `KeyZ`.
        app.keys_down.insert(KeyCode::KeyW);
        for _ in 0..24 {
            app.update_frame(0.05);
        }
        assert!(!app.handle_key_input_headless(KeyCode::BracketLeft, ElementState::Pressed, false));
        assert!(
            !app.rig.as_ref().unwrap().session.practice_tainted,
            "dropping a checkpoint must NOT taint run until recalled"
        );
        assert!(app.rig.as_ref().unwrap().practice_checkpoint.is_some());
        let cp_time = app.rig.as_ref().unwrap().session.race_time_s;

        for _ in 0..100 {
            app.update_frame(0.05);
        }
        let pre_rewind_t = app.rig.as_ref().unwrap().session.race_time_s;
        assert!(pre_rewind_t > cp_time + 4.5);

        assert!(!app.handle_key_input_headless(KeyCode::KeyZ, ElementState::Pressed, false));
        let post_rewind_t = app.rig.as_ref().unwrap().session.race_time_s;
        assert!(
            post_rewind_t < pre_rewind_t - 3.0,
            "KeyZ must rewind ~4 s: pre={pre_rewind_t}, post={post_rewind_t}"
        );
        assert!(app.rig.as_ref().unwrap().session.practice_tainted);
        assert_eq!(app.rig.as_ref().unwrap().session.practice_rewinds_used, 1);

        // 2. Recall checkpoint `]` twice cleanly without deleting checkpoint.
        assert!(!app.handle_key_input_headless(KeyCode::BracketRight, ElementState::Pressed, false));
        assert!(
            (app.rig.as_ref().unwrap().session.race_time_s - cp_time).abs() < 1e-4,
            "BracketRight must recall saved checkpoint"
        );
        assert!(app.rig.as_ref().unwrap().practice_checkpoint.is_some());
        app.update_frame(0.05);
        assert!(!app.handle_key_input_headless(KeyCode::BracketRight, ElementState::Pressed, false));
        assert!((app.rig.as_ref().unwrap().session.race_time_s - cp_time).abs() < 1e-4);

        // 3. Instant Sector Jumps via Digit8 (Split 1), Digit9 (Split 2), Digit7 (Start), and
        //    Pause Menu items 4/5/6 -> grounded pose, 0 speed, no phantom frame-1 split trigger.
        let s1_target = app
            .rig
            .as_ref()
            .unwrap()
            .session
            .resolve_sector_target(PracticeSector::Split1)
            .expect("Harwood Split 1")
            .0;
        assert!(!app.handle_key_input_headless(KeyCode::Digit8, ElementState::Pressed, false));
        assert!(
            (app.rig.as_ref().unwrap().session.projection.distance_m - s1_target).abs() < 25.0
        );
        assert!(app.rig.as_ref().unwrap().sim.state.speed_kmh < 1.0);
        app.keys_down.clear();
        app.update_frame(0.02);
        assert!(
            app.rig.as_ref().unwrap().session.split1_s.is_none(),
            "Split 1 sector jump must not fire phantom Split 1 chime"
        );
        assert!(!app.activate_pause_menu_choice_headless(super::PAUSE_IDX_PRACTICE_SPLIT2));
        assert_eq!(
            app.rig.as_ref().unwrap().session.practice_sector,
            PracticeSector::Split2
        );
        assert!(!app.activate_pause_menu_choice_headless(super::PAUSE_IDX_PRACTICE_START));
        assert_eq!(
            app.rig.as_ref().unwrap().session.practice_sector,
            PracticeSector::Start
        );

        // 4. Competitive Isolation — Single Stage: tainted finish writes NO PB, NO ghost, NO stages_completed.
        let stages_before = app.menu.active_profile().unwrap().stages_completed;
        {
            let r = app.rig.as_mut().unwrap();
            r.session.race_time_s = 77.7;
            assert!(r.session.finish_now().is_some());
        }
        app.update_frame(0.016);
        assert!(app.menu.records.get("Maps/track-41_O").is_none());
        assert!(!app.menu.replay_path_for_stage("Maps/track-41_O").exists());
        assert!(
            !app.menu
                .replay_path_for_stage("Maps/track-41_O")
                .with_extension("gho")
                .exists()
        );
        assert_eq!(
            app.menu.active_profile().unwrap().stages_completed,
            stages_before
        );
        let tainted_res = match &app.rig.as_ref().unwrap().session.phase {
            super::StagePhase::Finished(r) => r.clone(),
            _ => panic!("expected Finished"),
        };
        assert!(tainted_res.practice_tainted);
        let post_ov = app
            .menu
            .build_post_stage_results(&tainted_res, "Maps/track-41_O", "HARWOOD", None);
        assert!(
            post_ov
                .mode_badges
                .iter()
                .any(|(b, _)| b.contains("PRACTICE")),
            "tainted results must show Practice badge: {:?}",
            post_ov.mode_badges
        );

        // 5. Competitive Isolation — Rally Championship: tainted finish does NOT advance campaign
        //    AND keeps `rig.run_attempt_token` alive so `[R]` restart -> clean finish SUCCEEDS!
        app.menu.active_tab = super::MenuTab::Rally;
        let cmd = app.menu.handle_key(KeyCode::Enter, false);
        assert!(matches!(cmd, super::MenuCommand::LaunchDrive { .. }));
        let tok = app.menu.commit_launched_drive();
        assert!(tok.is_some());
        {
            let r = app.rig.as_mut().unwrap();
            r.run_attempt_token = tok;
            r.pb_submitted = false;
            r.session.reset();
            r.session.practice_tainted = true;
            r.session.phase = super::StagePhase::Running;
            r.session.race_time_s = 99.0;
            assert!(r.session.finish_now().is_some());
        }
        app.update_frame(0.016);
        assert_eq!(
            app.menu.active_campaign.as_ref().unwrap().current_stage_idx,
            0,
            "tainted practice finish must not advance Championship stage"
        );
        assert_eq!(
            app.rig.as_ref().unwrap().run_attempt_token,
            tok,
            "tainted practice finish must preserve run_attempt_token for subsequent [R] clean run"
        );
        // Now press [R] full restart -> taint cleared -> clean finish advances Championship!
        app.trigger_full_restart();
        assert!(!app.rig.as_ref().unwrap().session.practice_tainted);
        assert!(app.rig.as_ref().unwrap().practice_checkpoint.is_none());
        {
            let r = app.rig.as_mut().unwrap();
            r.session.phase = super::StagePhase::Running;
            r.session.race_time_s = 125.0;
            assert!(r.session.finish_now().is_some());
        }
        app.update_frame(0.016);
        assert!(
            app.menu.active_campaign.as_ref().unwrap().current_stage_idx >= 1
                || app.menu.active_campaign.as_ref().unwrap().active_service_park.is_some(),
            "clean [R] attempt after practice must officially record Championship stage"
        );

        // 6. Competitive Isolation — Hotseat: tainted finish does NOT record active driver turn
        //    AND keeps `active_run_attempt_token` alive until `[R]` clean attempt.
        app.menu.active_campaign = None;
        app.menu.active_tab = super::MenuTab::Rally;
        let _ = app.menu.handle_key(KeyCode::KeyH, false);
        assert!(app.menu.active_hotseat.is_some());
        let hs_cmd = app.menu.handle_key(KeyCode::Enter, false);
        assert!(matches!(hs_cmd, super::MenuCommand::LaunchDrive { .. }));
        let hs_tok = app.menu.commit_launched_drive();
        assert!(hs_tok.is_some());
        let hs_idx_before = app.menu.active_hotseat.as_ref().unwrap().active_driver_idx;
        let (hs_pb, _) = app.menu.submit_finish_for_context(
            "Maps/track-41_O",
            88.0,
            0.0,
            None,
            None,
            "XSARA",
            None,
            None,
            None,
            rbr_physics::VehicleDamageState::default(),
            None,
            None,
            true,
        );
        assert!(!hs_pb);
        assert_eq!(
            app.menu.active_hotseat.as_ref().unwrap().active_driver_idx,
            hs_idx_before,
            "tainted practice finish must not advance Hotseat driver turn"
        );
        assert!(
            app.menu.would_record_pb("Maps/track-41_O", 50.0, &None, hs_tok, false),
            "Hotseat attempt token must remain unconsumed after tainted practice finish"
        );

        // 7. Competitive Isolation — Rally School: tainted finish never writes medal or leaks
        //    prior historical Gold medal on PostStageResultsOverlay!
        app.menu.active_run_mode = super::ActiveRunMode::RallySchool { lesson_idx: 0 };
        app.menu.school.lessons[0].medal = rbr_gameplay::SchoolMedal::Gold;
        let (pb, _) = app.menu.submit_finish_for_context(
            "Maps/track-41_O",
            15.0,
            0.0,
            None,
            None,
            "XSARA",
            None,
            None,
            None,
            rbr_physics::VehicleDamageState::default(),
            Some(Ok(rbr_gameplay::SchoolMedal::Gold)),
            None,
            true,
        );
        assert!(!pb);
        let school_ov = app.menu.build_post_stage_results(
            &tainted_res,
            "Maps/track-41_O",
            "SCHOOL LESSON",
            None,
        );
        assert!(
            school_ov
                .standings_rows
                .iter()
                .any(|(k, v, _)| k == "PRACTICE ATTEMPT" && v == "NOT RECORDED"),
            "tainted School results must show PRACTICE ATTEMPT / NOT RECORDED instead of historical Gold: {:?}",
            school_ov.standings_rows
        );

        // 7. Guard Isolation: user rebinding KeyZ wins over Quick Rewind, and repeat/FreeFly are no-ops.
        app.trigger_full_restart();
        app.rig.as_mut().unwrap().session.phase = super::StagePhase::Running;
        app.rig.as_mut().unwrap().cam_mode = super::DriveCameraMode::FreeFly;
        assert!(!app.trigger_drop_checkpoint());
        assert!(!app.trigger_sector_jump(PracticeSector::Split1));
        app.rig.as_mut().unwrap().cam_mode = super::DriveCameraMode::Chase;
        let mut custom_binds = app.menu.bindings.clone();
        custom_binds.set(rbr_formats::profile::BindAction::Handbrake, "KeyZ");
        app.input_mgr.set_bindings(custom_binds);
        assert!(!app.handle_key_input_headless(KeyCode::KeyZ, ElementState::Pressed, false));
        assert!(
            !app.rig.as_ref().unwrap().session.practice_tainted,
            "rebound KeyZ action must win over Quick Rewind"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn p6_hud_customization_controls_persistence_live_propagation_and_hotkeys() {
        use rbr_formats::locale::LocaleCode;
        use rbr_render::{HudCustomization, HudPreset};
        use winit::event::ElementState;
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_p6_hud_custom_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).expect("mkdir tmp saves");

        // 1. Legacy controls.ini without [HUD] loads cleanly into Full @ 1.00x defaults.
        std::fs::write(
            tmp_saves.join("controls.ini"),
            "[INPUT]\nsteering_deadzone = 0.04\n[UI]\nlanguage = cze\n",
        )
        .expect("write legacy controls.ini");
        let mut menu = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-41_O"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            false,
            true,
        );
        assert_eq!(menu.locale_code, LocaleCode::Cze);
        assert_eq!(menu.hud_config, HudCustomization::default());
        assert_eq!(menu.hud_config.preset(), HudPreset::Full);
        assert_eq!(super::CONTROL_KEYBIND_ROW_START, 24);
        assert_eq!(super::CONTROLS_ROW_COUNT, 38);

        // 2. Keyboard edit of [5] CONTROLS rows 16..=23 (Preset, Scale, 6 widget toggles) +
        //    controls.ini auto-save & fresh LauncherMenu reload round-trip.
        menu.active_tab = super::MenuTab::Controls;
        menu.selected_control_row = super::CONTROL_ROW_HUD_PRESET;
        let cmd_preset = menu.handle_key(KeyCode::ArrowRight, true);
        assert!(menu.open, "editing HUD preset must not close controls menu");
        assert_eq!(menu.hud_config.preset(), HudPreset::Minimal);
        assert!(matches!(
            cmd_preset,
            super::MenuCommand::ApplyLiveControls { hud_config, .. }
                if hud_config.preset() == HudPreset::Minimal
        ));

        // Step scale up 5x (1.00 -> 1.25) and toggle Telemetry Graph ON (-> Custom preset).
        menu.selected_control_row = super::CONTROL_ROW_HUD_SCALE;
        for _ in 0..5 {
            let _ = menu.handle_key(KeyCode::ArrowRight, true);
        }
        assert!((menu.hud_config.hud_scale - 1.25).abs() < 1e-4);

        menu.selected_control_row = super::CONTROL_ROW_HUD_TELEMETRY;
        let _ = menu.handle_key(KeyCode::Enter, true);
        assert!(menu.hud_config.show_telemetry_graph);
        assert_eq!(menu.hud_config.preset(), HudPreset::Custom);

        // Mouse click on currently-selected CONTROL_ROW_HUD_TIMER toggles show_timer live.
        menu.selected_control_row = super::CONTROL_ROW_HUD_TIMER;
        let before_timer = menu.hud_config.show_timer;
        let overlay = menu.to_overlay_state();
        let viewport = (1280u32, 720u32);
        let mut clicked = false;
        for py in (140..660).step_by(6) {
            if matches!(
                rbr_render::menu_hit_test(viewport, (260.0, py as f32), &overlay),
                rbr_render::MenuHit::PanelRow(r) if r == super::CONTROL_ROW_HUD_TIMER
            ) {
                let (cmd, hit) = menu.handle_mouse_click(viewport, 260.0, py as f32, true);
                assert!(hit);
                assert!(matches!(cmd, super::MenuCommand::ApplyLiveControls { .. }));
                clicked = true;
                break;
            }
        }
        assert!(clicked, "expected PanelRow hit for CONTROL_ROW_HUD_TIMER");
        assert_eq!(menu.hud_config.show_timer, !before_timer);

        // Verify persisted [HUD] round-trip in a fresh LauncherMenu::new.
        let reloaded = super::LauncherMenu::new(
            &root,
            tmp_saves.clone(),
            Some("Maps/track-41_O"),
            Some("Cars/XSARA/XSARA.sgc"),
            "dry",
            false,
            true,
        );
        assert_eq!(reloaded.hud_config, menu.hud_config);
        assert_eq!(reloaded.locale_code, LocaleCode::Cze);

        // 3. [R] Reset restores HudCustomization::default() while preserving LocaleCode::Cze.
        let _ = menu.handle_key(KeyCode::KeyR, true);
        assert_eq!(menu.hud_config, HudCustomization::default());
        assert_eq!(menu.locale_code, LocaleCode::Cze);

        // Verify remaining widget toggle rows exist and toggle cleanly via Enter.
        for row in [
            super::CONTROL_ROW_HUD_PACENOTES,
            super::CONTROL_ROW_HUD_DASH,
            super::CONTROL_ROW_HUD_STATUS,
            super::CONTROL_ROW_HUD_MIRROR,
        ] {
            menu.selected_control_row = row;
            let _ = menu.handle_key(KeyCode::Enter, true);
        }
        assert!(!menu.hud_config.show_pacenotes);
        assert!(!menu.hud_config.show_dash);
        assert!(!menu.hud_config.show_status_bar);
        assert!(!menu.hud_config.show_virtual_mirror);
        let _ = menu.handle_key(KeyCode::KeyR, true);
        assert_eq!(menu.hud_config, HudCustomization::default());

        // 4. Live propagation through ViewerApp Pause -> Controls -> edit HUD -> Resume without
        //    restarting stage (`race_time_s` preserved) + [G]/[I]/[H] hotkey sync!
        let mut cli = test_cli_args(root.clone());
        cli.saves_dir = tmp_saves.clone();
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build Harwood rig");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);
        app.update_frame(0.05);
        app.update_frame(0.05);
        let race_t_before = app.rig.as_ref().unwrap().session.race_time_s;
        assert!(race_t_before > 0.0);

        // Apply live HUD update (timer OFF, mirror OFF, scale 1.25x) via Controls command.
        let mut live_cfg = app.menu.hud_config;
        live_cfg.show_timer = false;
        live_cfg.show_virtual_mirror = false;
        live_cfg.hud_scale = 1.25;
        app.execute_menu_command_headless(super::MenuCommand::ApplyLiveControls {
            filter: app.menu.input_filter,
            ffb: app.menu.ffb_settings,
            bindings: Box::new(app.menu.bindings.clone()),
            voice_pack: app.menu.active_voice_pack_id(),
            pacenote_style: app.menu.active_pacenote_style(),
            pacenote_lead_s: app.menu.pacenote_lead_s,
            fidelity_mode: app.menu.fidelity_mode,
            hud_config: live_cfg,
        });
        assert_eq!(
            app.rig.as_ref().unwrap().session.race_time_s,
            race_t_before,
            "HUD customization live update must never restart active stage"
        );
        assert!(!app.rig.as_ref().unwrap().virtual_mirror_enabled);
        let hud_live = super::build_hud_state_localized(
            app.rig.as_ref().unwrap(),
            None,
            None,
            None,
            app.input_mgr.bindings(),
            Some(&app.menu),
        );
        assert!(!hud_live.hud_config.show_timer);
        assert!(!hud_live.virtual_mirror_active);
        assert!((hud_live.hud_config.hud_scale - 1.25).abs() < 1e-4);
        assert!(hud_live.telemetry_graph.is_none());

        // [I] toggles virtual_mirror_enabled AND syncs menu.hud_config.show_virtual_mirror.
        assert!(!app.handle_key_input_headless(KeyCode::KeyI, ElementState::Pressed, false));
        assert!(app.rig.as_ref().unwrap().virtual_mirror_enabled);
        assert!(app.menu.hud_config.show_virtual_mirror);

        // [H] when show_dash is false restores show_dash = true + HudDashMode::Digidash.
        app.menu.hud_config.show_dash = false;
        app.rig.as_mut().unwrap().dash_mode = rbr_render::HudDashMode::Off;
        assert!(!app.handle_key_input_headless(KeyCode::KeyH, ElementState::Pressed, false));
        assert!(app.menu.hud_config.show_dash);
        assert_eq!(
            app.rig.as_ref().unwrap().dash_mode,
            rbr_render::HudDashMode::Digidash
        );

        // [G] toggles telemetry graph live in-memory without touching controls.ini on disk.
        let ini_before_g = std::fs::read_to_string(tmp_saves.join("controls.ini")).unwrap();
        assert!(!app.menu.hud_config.show_telemetry_graph);
        assert!(!app.handle_key_input_headless(KeyCode::KeyG, ElementState::Pressed, false));
        assert!(app.menu.hud_config.show_telemetry_graph);
        let ini_after_g = std::fs::read_to_string(tmp_saves.join("controls.ini")).unwrap();
        assert_eq!(ini_before_g, ini_after_g, "[G] hotkey must not write disk");
        let hud_with_telem = super::build_hud_state_localized(
            app.rig.as_ref().unwrap(),
            None,
            None,
            None,
            app.input_mgr.bindings(),
            Some(&app.menu),
        );
        assert!(hud_with_telem.telemetry_graph.is_some());

        // User-rebound KeyG takes precedence over telemetry graph toggle.
        let mut custom_binds = app.menu.bindings.clone();
        custom_binds.set(rbr_formats::profile::BindAction::Handbrake, "KeyG");
        app.input_mgr.set_bindings(custom_binds);
        assert!(!app.handle_key_input_headless(KeyCode::KeyG, ElementState::Pressed, false));
        assert!(
            app.menu.hud_config.show_telemetry_graph,
            "rebound KeyG driving action must win over telemetry graph toggle"
        );

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }

    #[test]
    fn p6_telemetry_graph_ping_pong_zero_alloc_and_rewind_truncation() {
        use std::sync::Arc;
        use winit::event::ElementState;
        use winit::keyboard::KeyCode;

        let root = std::path::PathBuf::from("../../out/rbr_game");
        if !root.is_dir() {
            return;
        }
        let tmp_saves = std::env::temp_dir().join(format!(
            "rbr_p6_telem_pingpong_e2e_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_saves);
        std::fs::create_dir_all(&tmp_saves).expect("mkdir tmp saves");

        let mut cli = test_cli_args(root.clone());
        cli.saves_dir = tmp_saves.clone();
        cli.stage = Some("Maps/track-41_O".to_string());
        cli.car = Some("Cars/XSARA/XSARA.sgc".to_string());
        cli.drive = true;
        cli.no_countdown = true;
        let (_scene, rig) = super::build_scene_and_rig(&cli, None).expect("build Harwood rig");
        let mut app = make_headless_viewer_app(&root, tmp_saves.clone(), cli, rig, None);

        // Capture the 2 pre-allocated ping-pong Arc slot identities BEFORE stepping.
        let slot0_ptr = Arc::as_ptr(&app.rig.as_ref().unwrap().telemetry_hud_slots[0]);
        let slot1_ptr = Arc::as_ptr(&app.rig.as_ref().unwrap().telemetry_hud_slots[1]);
        assert_ne!(slot0_ptr, slot1_ptr);

        // Toggle telemetry graph ON via [G], hold throttle, and step 15 frames @ 0.04 s (0.6 s).
        assert!(!app.handle_key_input_headless(KeyCode::KeyG, ElementState::Pressed, false));
        assert!(app.menu.hud_config.show_telemetry_graph);
        app.keys_down.insert(KeyCode::ArrowUp);
        let mut saw_slot0 = false;
        let mut saw_slot1 = false;
        for _ in 0..15 {
            app.update_frame(0.04);
            let hud = super::build_hud_state_localized(
                app.rig.as_ref().unwrap(),
                None,
                None,
                None,
                app.input_mgr.bindings(),
                Some(&app.menu),
            );
            let tg = hud.telemetry_graph.as_ref().expect("telemetry_graph active");
            let ptr = Arc::as_ptr(tg);
            assert!(
                ptr == slot0_ptr || ptr == slot1_ptr,
                "ping-pong TelemetryGraphOverlay must reuse pre-allocated Arc slots without reallocation"
            );
            saw_slot0 |= ptr == slot0_ptr;
            saw_slot1 |= ptr == slot1_ptr;
        }
        assert!(
            saw_slot0 && saw_slot1,
            "expected ping-pong swap to alternate across both pre-allocated slots"
        );
        let rig_ref = app.rig.as_ref().unwrap();
        assert!(
            rig_ref.telemetry_history.len() >= 12,
            "expected >= 12 samples at 30 Hz over 0.6 s, got {}",
            rig_ref.telemetry_history.len()
        );
        let latest = rig_ref.telemetry_history.latest().expect("latest sample");
        assert!(latest.throttle > 0.5 && latest.speed_kmh.is_finite());

        // Advance to > 5.0 s so Quick Rewind (`[Z]` -4.0 s) rewinds into mid-history.
        for _ in 0..120 {
            app.update_frame(0.04);
        }
        let pre_rewind_t = app.rig.as_ref().unwrap().session.race_time_s;
        assert!(pre_rewind_t >= 5.0, "expected >= 5.0 s before rewind, got {pre_rewind_t}");
        let pre_rewind_len = app.rig.as_ref().unwrap().telemetry_history.len();
        assert!(pre_rewind_len >= 100);

        assert!(!app.handle_key_input_headless(KeyCode::KeyZ, ElementState::Pressed, false));
        let post_rewind_t = app.rig.as_ref().unwrap().session.race_time_s;
        assert!(post_rewind_t < pre_rewind_t - 2.0);
        let hist = &app.rig.as_ref().unwrap().telemetry_history;
        assert!(
            !hist.is_empty() && hist.len() < pre_rewind_len,
            "Quick Rewind must truncate future samples while preserving pre-rewind lead-in (len={}, pre={pre_rewind_len})",
            hist.len()
        );
        assert!(
            hist.latest().unwrap().stage_time_s <= post_rewind_t + 1e-3,
            "truncated telemetry must not retain samples beyond rewound stage time"
        );

        // Checkpoint Recall (`]` after `[`) clears telemetry history cleanly.
        assert!(!app.handle_key_input_headless(KeyCode::BracketLeft, ElementState::Pressed, false));
        for _ in 0..10 {
            app.update_frame(0.04);
        }
        assert!(!app.rig.as_ref().unwrap().telemetry_history.is_empty());
        assert!(!app.handle_key_input_headless(KeyCode::BracketRight, ElementState::Pressed, false));
        assert!(app.rig.as_ref().unwrap().telemetry_history.is_empty());
        assert_eq!(
            super::build_hud_state_localized(
                app.rig.as_ref().unwrap(),
                None,
                None,
                None,
                app.input_mgr.bindings(),
                Some(&app.menu),
            )
            .telemetry_graph
            .unwrap()
            .sample_count,
            0
        );

        // Instant Sector Jump (`8`) and Full Restart (`R`) clear telemetry history cleanly.
        for _ in 0..10 {
            app.update_frame(0.04);
        }
        assert!(!app.rig.as_ref().unwrap().telemetry_history.is_empty());
        assert!(!app.handle_key_input_headless(KeyCode::Digit8, ElementState::Pressed, false));
        assert!(app.rig.as_ref().unwrap().telemetry_history.is_empty());

        for _ in 0..10 {
            app.update_frame(0.04);
        }
        assert!(!app.rig.as_ref().unwrap().telemetry_history.is_empty());
        app.trigger_full_restart();
        assert!(app.rig.as_ref().unwrap().telemetry_history.is_empty());

        let _ = std::fs::remove_dir_all(&tmp_saves);
    }
}
