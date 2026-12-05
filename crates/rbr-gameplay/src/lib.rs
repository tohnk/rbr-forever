//! Rally stage loop, driveline progress/respawn, co-driver pacenote scheduler, and NGP 7.5 UDP
//! telemetry packet encoder (`rbr.telemetry.data.TelemetryData.h`).
//!
//! Coordinates operate in RBR Physics RH Z-up world space, matching `.lbs`/`.trk` drivelines and
//! `rbr_physics::VehicleState`.

pub mod deterministic_replay;
pub mod driveline;
pub mod pacenotes;
pub mod practice;
pub mod rally;
pub mod replay_session;
pub mod school;
pub mod stage_loop;
pub mod telemetry;
pub mod tv_camera;

use thiserror::Error;

pub use deterministic_replay::{
    BitwiseDeterminismReport, DeterministicReplayConfig, DeterministicReplayResult,
    DeterministicRunSummary, simulate_rpl_deterministically, verify_rpl_bitwise_determinism,
};

pub use driveline::{
    DrivelineProjection, DrivelineSample, DrivelineTrack, ReplayDrivelineCursor,
};
pub use pacenotes::{
    HudPaceNote, PaceNoteCursorSnapshot, PaceNoteLink, PaceNoteScheduler, PaceNoteTrigger,
};
pub use practice::{
    PracticeCheckpoint, PracticeRewindBuffer, PracticeSector, PracticeSnapshot, REWIND_CAPACITY,
    REWIND_SAMPLE_INTERVAL_S, REWIND_STEP_S, REWIND_WINDOW_S, StageSessionSnapshot,
};
pub use rbr_formats::fidelity::FidelityMode;
pub use rally::{
    AiBulletinKind, AiStageBulletin, CHAMPIONSHIP_POINTS, HotseatDriver, HotseatMode,
    HotseatSession, RallyCampaign, RallyStageEntry, SERVICE_OVERTIME_PENALTY_PER_MIN_S,
    ServiceParkSession, ServiceRepairItem, StandingEntry,
};
pub use replay_session::{
    ReplayPlayer, ReplayPose, ReplayRecorder, ReplayResetKind, ReplayTimelineSummary,
    analyze_replay_timeline,
};
pub use school::{RallySchoolCurriculum, RallySchoolLesson, SchoolMedal, SchoolTriggerSession};
pub use stage_loop::{
    BannerKind, CALL_FOR_HELP_MAX_SPEED_MPS, CALL_FOR_HELP_PENALTY_S, DamageSpeechKind,
    IncidentSpeechKind, OFFSTAGE_RETIRE_DELAY_S, OUTSIDE_ASSISTANCE_CHARGE_DELAY_S,
    OUTSIDE_ASSISTANCE_PENALTY_REALISTIC_S, OUTSIDE_ASSISTANCE_PENALTY_REDUCED_S,
    OUTSIDE_ASSISTANCE_PENALTY_SAFE_S, OutsideAssistanceRule, SPARE_TYRE_CHANGE_PENALTY_S,
    STAGE_TIME_LIMIT_S, StageBanner, StageEvent, StagePhase, StageResult, StageRetireReason,
    StageSession, TERMINAL_DAMAGE_RETIRE_DELAY_S, format_stage_time,
};
pub use telemetry::{
    NGP_DEFAULT_UDP_ADDR, NGP_TELEMETRY_PACKET_SIZE, NgpTelemetryPacket,
    TELEMETRY_HISTORY_CAPACITY, TELEMETRY_SAMPLE_DT_S, TELEMETRY_SAMPLE_HZ, TelemetryHistory,
    TelemetrySample, UdpTelemetryBroadcaster,
};
pub use tv_camera::{TracksideTvCameraController, TvCameraFrame};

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
