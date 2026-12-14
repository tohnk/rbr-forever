//! Rally stage loop, driveline progress/respawn, co-driver pacenote scheduler, and NGP 7.5 UDP
//! telemetry packet encoder (`rbr.telemetry.data.TelemetryData.h`).
//!
//! Coordinates operate in RBR Physics RH Z-up world space, matching `.lbs`/`.trk` drivelines and
//! `rbr_physics::VehicleState`.

pub mod deterministic_replay;
pub mod director;
pub mod director_ui;
pub mod driveline;
pub mod pacenotes;
pub mod rally;
pub mod replay_session;
pub mod school;
pub mod stage_loop;
pub mod telemetry;
pub mod telemetry_export;
pub mod trophy_room;
pub mod tv_camera;
pub mod weather;

use thiserror::Error;

pub use deterministic_replay::{
    BitwiseDeterminismReport, DeterministicReplayConfig, DeterministicReplayResult,
    DeterministicRunSummary, simulate_rpl_deterministically, verify_rpl_bitwise_determinism,
};

pub use director::{
    DC_DEFAULT_CHASE_FOV_DEG, DC_FOV_NEAR_HUD_DURATION_S, DC_RECORDER_MAX_SAMPLES,
    DC_RECORDER_SMOOTH_DURATIONS_S, DC_RECORDER_STEP_S, DC_RIP_RICHARD_SCENES, Dc360Mode,
    DcAmbientSound, DcAutoFovMode, DcAutoStageCamPoint, DcAutoStageState, DcCamPose, DcCameraId,
    DcCameraSettings, DcCarSample, DcChaseMode, DcCore, DcDebugTelemetry, DcDroneParams,
    DcFrameContext, DcFreecamInput, DcMat3, DcMemorialScene, DcPerlin1D, DcPidParams, DcPidState,
    DcRecorderState, DcRoadsideMode, DcRunMode, DcShakeMode, DcSmoothLevel, DcToast,
    dc_camera_look_at, dc_euler_lerp_shortest_yaw, dc_vec_to_euler, rbr_to_render_vec3,
    render_to_rbr_vec3, wrap_angle_pi,
};
pub use director_ui::{
    DC_REPEAT_INITIAL_DELAY_S, DC_REPEAT_INTERVAL_S, DC_TUTORIAL_PAGE_COUNT, DcController,
    DcHotkeyManager, DcInputGroup, DcMenuId, DcMenuItemKind, DcMenuRowSpec, DcOverlaySnapshot,
    DcRenderHelpPanel, DcRenderMenuPanel, DcRenderMenuRow, DcRenderTutorialPanel, DcTutorialState,
    dc_vk,
};
pub use driveline::{
    DrivelineProjection, DrivelineSample, DrivelineTrack, ReplayDrivelineCursor,
};
pub use pacenotes::{
    DEFAULT_CALLOUT_LEAD_S, DISTANCE_CALL_NOTE_ID, HudPaceNote, PaceNoteCursorSnapshot,
    PaceNoteLink, PaceNoteScheduler, PaceNoteTrigger, Upcoming3dPacenote,
};
pub use rally::{
    AI_FALSE_START_PENALTIES_S, AiBulletinKind, AiDriverRuntimeState, AiStageBulletin,
    AiTeamBudgetState, CHAMPIONSHIP_POINTS, HOTSEAT_FALLBACK_SPLIT1_S, HOTSEAT_FALLBACK_SPLIT2_S,
    HOTSEAT_RETIRED_STAGE_TIME_S, HOTSEAT_NAME_MAX_CHARS, HotseatDriver, HotseatMode,
    HotseatSession, HotseatSetupDraft, RallyCampaign,
    RallyStageEntry, RepairNodePhase, SERVICE_OVERNIGHT_MINUTES,
    SERVICE_OVERTIME_PENALTY_PER_MIN_S, SERVICE_PRE_RALLY_MINUTES, SERVICE_SHORT_MINUTES,
    STANDINGS_DNF_SENTINEL_S, ServiceOvertimeRule, ServiceParkSession, ServiceRepairItem,
    ServiceRepairTreeNode, StandingEntry, compute_ai_part_repair_cost_and_time,
    export_stage_times_txt, retail_ai_par_multiplier, retail_service_after_minutes,
    synthesize_stage_par_time_s,
};
pub use replay_session::{
    ReplayPlayer, ReplayPose, ReplayRecorder, ReplayResetKind, ReplayTimelineSummary,
    analyze_replay_timeline,
};
pub use school::{
    RallySchoolCurriculum, RallySchoolLesson, SCHOOL_ALL_GOLD_CAR_SLOT, SCHOOL_OOB_FAULT_KEYS,
    SCHOOL_STAGE_UNLOCKS, SchoolCriterionStatus, SchoolDiplomaTrack, SchoolGateScoreRow,
    SchoolMedal, SchoolPassOutcome, SchoolPostRunReport, SchoolSpeedCoachingKind,
    SchoolSpeedZoneScoreRow, SchoolTriggerSession,
};
pub use stage_loop::{
    BannerKind, CALL_FOR_HELP_COOLDOWN_S, CALL_FOR_HELP_MAX_SPEED_MPS,
    CALL_FOR_HELP_MIN_RACE_TIME_S, CALL_FOR_HELP_PENALTY_S, CallForHelpGroundProbe,
    CallForHelpRejectReason, DEFAULT_COUNTDOWN_S, DamageSpeechKind, FALSE_START_PENALTY_S,
    FEW_WHEELS_CFH_PROMPT_S, IncidentSpeechKind, OFFSTAGE_RETIRE_DELAY_S,
    OUTSIDE_ASSISTANCE_CHARGE_DELAY_S, OUTSIDE_ASSISTANCE_PENALTY_REALISTIC_S,
    OUTSIDE_ASSISTANCE_PENALTY_REDUCED_S, OUTSIDE_ASSISTANCE_PENALTY_SAFE_S,
    OutsideAssistanceRule, RALLY_FALSE_START_PENALTIES_S, RESCUE_HELICOPTER_RETIRE_DELAY_S,
    SPARE_TYRE_CHANGE_PENALTY_S, STAGE_TIME_LIMIT_S, STOP_CONTROL_WAIT_S,
    STOPPED_MIN_STAGE_TIME_S, STOPPED_PROGRESS_DELTA_M, STOPPED_RETIRE_TICKS_NGP,
    STOPPED_SAMPLE_INTERVAL_S, SpectatorIncidentOutcome, StageBanner, StageEvent, StagePhase,
    StageResult, StageRetireReason, StageSession, TERMINAL_DAMAGE_RETIRE_DELAY_S,
    format_stage_time, stage_damage_difficulty_for_mode,
};
pub use telemetry::{
    NGP_DEFAULT_UDP_ADDR, NGP_TELEMETRY_PACKET_SIZE, NgpTelemetryPacket,
    TELEMETRY_DEFAULT_RECORD_RATE_HZ, TELEMETRY_DEFAULT_UDP_HOST, TELEMETRY_DEFAULT_UDP_PORT,
    TELEMETRY_DEFAULT_UDP_RATE_HZ, TELEMETRY_RECORD_RATE_PRESETS, TELEMETRY_UDP_RATE_PRESETS,
    TelemetryConfig, UdpTelemetryBroadcaster,
};
pub use telemetry_export::{
    MAX_RECORDED_TELEMETRY_SAMPLES, MOTEC_CHANNEL_COUNT, MOTEC_LDCHAN_SIZE, MOTEC_LDEVENT_SIZE,
    MOTEC_LDHEAD_SIZE, MOTEC_LDVEHICLE_SIZE, MOTEC_LDVENUE_SIZE, NGP_ALL_TSV_COLUMN_COUNT,
    TelemetryBeacon, TelemetryFlushReport, TelemetryRecorder, TelemetryRunMetadata,
    ngp_all_tsv_columns, sanitize_filename_component,
};
pub use trophy_room::{
    SCHOOL_LESSON_BSTRINGS_KEYS, SCHOOL_LESSON_NAMES, TROPHY_RALLY_STAGE_IDS,
    TROPHY_WALL_ASSET_PREFIXES, TROPHY_WALL_NAMES, TrophyCabinetState, TrophyShelf, TrophySlot,
    TrophyTier, TrophyWall,
};
pub use tv_camera::{TracksideTvCameraController, TvCameraFrame};
pub use weather::{
    DynamicWeatherDaemon, QuickWeatherSelection, SeasonStageWeather, SeasonWeatherPlan,
    SeasonWeatherTrend, filter_non_fog_weather_rows, find_overcast_dry_row_for_stage,
    generate_rally_season_weather, is_fog_weather_type, roll_season_weather_trend,
    season_weather_step_sign, season_weather_trend_prob, step_season_weather_index,
};

#[derive(Debug, Error)]
pub enum GameplayError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("format parse error: {0}")]
    Format(#[from] rbr_formats::FormatError),
    #[error("invalid stage gameplay data: {0}")]
    InvalidData(String),
}

pub type Result<T> = std::result::Result<T, GameplayError>;
