//! Native pure-Rust real-time audio engine for Richard Burns Rally (`rbr-audio`).
//!
//! Architecture:
//! - Lock-free continuous telemetry updates via `AtomicVehicleParams` (main thread -> audio callback)
//! - Bounded RT command mailbox (`AudioMailbox`) with per-block consumption limits, atomic stage
//!   reset generation, and off-thread `Arc<AudioClip>` retirement (zero RT callback heap allocs/frees)
//! - Native RSF `AudioFMOD/*.bank` Studio synthesizer (continuous + authored discrete events) +
//!   stock `audio.dat` `.eng` multi-RPM granular synthesis with `cars.ini` `750 Hz` cabin low-pass
//! - Per-wheel surface rolling, tyre scrub, `CAR::RUMBLE`, `SkidWater`, procedural rain, stereo
//!   trackside wall reflections, Doppler pitch shift decoupled from FMOD gates, stereo Frontend /
//!   Service Park / Replay music (`Audio/Sound.ini`), and sequential co-driver `.ogg` pacenotes
//! - Cross-platform `cpal` output stream with zero-alloc stack-chunked `I16`/`U16` conversion,
//!   pre-prepared DSP rate invariants, and lossless headless fallback preserving the prepared mixer.

pub(crate) mod convolution;
pub mod decoder;
pub mod dsp;
pub mod engine_synth;
pub mod fmod_synth;
pub(crate) mod linux_audio;
pub mod mixer;

use std::collections::{HashMap, VecDeque};
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

#[cfg(not(target_os = "linux"))]
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
#[cfg(not(target_os = "linux"))]
use cpal::{SampleFormat, Stream as AudioOutputStream};
#[cfg(target_os = "linux")]
use linux_audio::LinuxAudioStream as AudioOutputStream;
pub use linux_audio::mix_into_f32_le_bytes_zero_alloc;
use rbr_formats::dat::DatArchive;
use rbr_formats::ini::{
    AmbientFxIni, AudioIniConfig, CarEffectsIni, CarsAudioIni, ImpactSoundIni, IngameSoundDefs,
    IniDoc, ServiceSfxIni, SoundMusicConfig,
};
use rbr_formats::locale::LocaleCode;
use rbr_gameplay::{DamageSpeechKind, IncidentSpeechKind, StageEvent};
use rbr_physics::{CarInputs, SurfaceType, VehicleState};
use thiserror::Error;

pub use decoder::{
    AudioClip, MAX_COMPRESSED_AUDIO_BYTES, MAX_DECODED_FRAMES, OggTrackMetadata, StereoAudioClip,
    decode_audio_bytes, decode_audio_bytes_stereo, decode_ogg, decode_ogg_stereo, decode_wav,
    decode_wav_loop_points, decode_wav_stereo, extract_ogg_track_metadata, load_audio_file,
    load_audio_file_stereo,
};
pub use dsp::{Biquad, BusDspChain, ProceduralRainSynth, RetailCarTenBandEq, RetailInteriorLp};
pub use engine_synth::{EngineSynth, FmodBankSummary};
pub use fmod_synth::{
    DiscreteEventOutcome, FmodBankSynth, FmodContinuousEvent, FmodDiscreteEvent,
    FmodDiscreteRuntime, FmodEvalParams, FmodOneShotBank, FmodPcmLoop, FmodTriggeredClip,
};
pub use mixer::{
    AmbientAudioClips, AudioMixerGains, AudioVehicleParams, CarAudioExtras, DistanceBus,
    MAX_AMBIENT_POINT_VOICES, MAX_CODRIVER_PREVIEW_QUEUE, MAX_CODRIVER_QUEUE, MAX_ONE_SHOTS,
    MAX_RETIRED_CLIPS, MixerState, MusicMode, RETAIL_EXHAUST_POP_SEQS, SpeechPriority,
    SurfaceAudioClass, UiSfxKind, VoiceBus, compute_retail_tyre_sound_gain,
    rbr_slider_to_linear_gain, retail_surface_gravel_base_pitch, retail_surface_is_tarmac,
    retail_surface_tyre_pitch_factor,
};

/// Exact 93-entry NGP 7.5 on-road material ID table from `NGP.dll!0x10185280..0x101852dd`
/// (queried by `NGP.dll!0x1002d430..0x1002d45b`, patched at `RBR!0x004d60e0` & `0x004d6112` to
/// gate off-road brush scrapes `COffroad` `0x004ace10`, `A3a-O4-1`). Includes `Water_Surface`
/// (`157`) and NGP's 15 additional on-road surfaces (`33..35, 73, 89..94, 116, 161..163, 254`),
/// while excluding vanilla-only `72` and `156`.
///
/// Provenance: ngp_dll:0x1002d430, ngp_dll:0x10185280, rbr_sse_non4gb:0x004d60e0, rbr_sse_non4gb:0x004ace10
const RETAIL_ONROAD_MATERIAL_IDS: [u32; 93] = [
    1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15, 17, 18, 19, 21, 22, 23, 33, 34, 35, 37, 38, 39, 41,
    42, 43, 45, 46, 47, 49, 50, 51, 53, 54, 55, 65, 66, 67, 69, 70, 71, 73, 74, 75, 77, 78, 79,
    81, 82, 83, 85, 86, 87, 89, 90, 91, 92, 93, 94, 101, 102, 103, 116, 117, 118, 119, 153, 154,
    155, 157, 161, 162, 163, 177, 178, 179, 181, 182, 183, 185, 186, 187, 189, 190, 191, 193, 194,
    195, 197, 198, 199, 254,
];

/// Returns `true` when a grounded wheel's material ID is off-road per `NGP.dll!0x1002d430`
/// (`0x10185280..0x101852dd`, `A3a-O4-1`). When `surface_id == 0` (synthetic tests without an
/// authored RBR material ID), falls back to `SurfaceType::Grass`.
#[must_use]
pub fn is_offroad_material_id(surface_id: u32, surface_type: SurfaceType) -> bool {
    if surface_id == 0 {
        return matches!(surface_type, SurfaceType::Grass);
    }
    RETAIL_ONROAD_MATERIAL_IDS.binary_search(&surface_id).is_err()
}

/// Maps an RSF `Plugins/PaceNote/` voice pack path (e.g. `"french/male/christophe"`) to the
/// retail 3-letter `Audio/Speech/Broken/<Loc>/` & `Audio/RallyIncident/<Loc>/` directory
/// (`RBR!0x004b8030`: `Czh`, `Eng`, `Fre`, `Ger`, `Ita`, `Pol`, `Spa`; defaults to `"Eng"`).
#[must_use]
pub fn locale_dir_for_voice_pack(voice_pack: Option<&str>) -> &'static str {
    let Some(raw) = voice_pack else {
        return "Eng";
    };
    let lower = raw.trim().to_ascii_lowercase();
    let head = lower
        .split(['/', '\\', '_', '-', ' '])
        .find(|s| !s.is_empty())
        .unwrap_or("");
    match head {
        "czech" | "czh" | "cz" | "cs" => "Czh",
        "french" | "fre" | "fr" | "francais" => "Fre",
        "german" | "ger" | "de" | "deutsch" => "Ger",
        "italian" | "ita" | "it" | "italiano" => "Ita",
        "polish" | "pol" | "pl" | "polski" => "Pol",
        "spanish" | "spa" | "es" | "espanol" => "Spa",
        _ => "Eng",
    }
}

/// Maximum queued RT commands retained in the bounded producer->callback mailbox.
pub const MAX_PENDING_COMMANDS: usize = 128;
/// Maximum RT commands consumed during a single audio callback block (bounded callback work).
pub const MAX_COMMANDS_PER_BLOCK: usize = 32;
/// Fixed-capacity off-thread retirement queue size for expired/evicted `Arc<AudioClip>`s.
const MAX_MAILBOX_RETIRED: usize = 256;

#[derive(Debug, Error)]
pub enum AudioError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("audio decode error: {0}")]
    Decode(String),
    #[error("audio output device error: {0}")]
    Device(String),
}

pub type Result<T> = std::result::Result<T, AudioError>;

/// Spatial collision/prop audio material classification (`audio.dat` `Impact/*` pools).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImpactAudioKind {
    HardWall,
    WoodFence,
    PanelDetach,
    SoftBank,
}

/// Complete replay telemetry snapshot passed to `AudioEngine::update_replay_frame`.
#[derive(Debug, Clone, Copy)]
pub struct ReplayAudioFrame {
    pub engine_rpm: f32,
    pub throttle: f32,
    pub brake: f32,
    pub speed_mps: f32,
    pub gear_idx: i32,
    pub wheel_speeds_kmh: [f32; 4],
    pub wheel_grounded: [bool; 4],
    pub wheel_surfaces: [SurfaceAudioClass; 4],
    pub interior_view: bool,
    pub paused: bool,
    pub camera_distance_m: f32,
    pub camera_cone_deg: f32,
    pub doppler_ratio: f32,
    pub source_pan: f32,
    pub wheel_pans: [f32; 4],
    /// Full 360° listener-relative 3D car azimuth in degrees (`[-180, +180]`; `NaN` falls back to `source_pan.asin()`).
    pub source_azimuth_deg: f32,
    /// Full 360° listener-relative 3D wheel azimuths in degrees (`[-180, +180]`; `NaN` falls back to `wheel_pans.asin()`).
    pub wheel_azimuths_deg: [f32; 4],
    /// Whether the replayed vehicle is turbocharged (`RA2-3`; naturally-aspirated cars emit zero boost).
    pub has_turbo: bool,
    /// `true` when all 4 wheels are grounded on off-road materials per `RBR!0x004d5fa0` (`E2-L3`).
    pub all_wheels_offroad: bool,
    /// `true` when the left cabin door is open/dangling (`state == 1`) or detached (`state == 2`)
    /// per `RBR!0x004ac220` / `0x004ac260`.
    pub door_open_l: bool,
    /// `true` when the right cabin door is open/dangling (`state == 1`) or detached (`state == 2`)
    /// per `RBR!0x004ac220` / `0x004ac260`.
    pub door_open_r: bool,
    /// Per-wheel authored surface material IDs (`0..=255`) from `ReplayFrame::surface_id`
    /// (`RBR!0x004d6453`, `0x004d73d4`, `R1-A3a-5`).
    pub wheel_surface_ids: [u8; 4],
    /// Per-wheel positive suspension bump velocity in `m/s` (`[0.0, 0.2]` in retail replays,
    /// `RBR!0x005fd794..0x005fd8fa`, `R1-A3a-5`).
    pub wheel_bump_vel_mps: [f32; 4],
}

impl Default for ReplayAudioFrame {
    fn default() -> Self {
        Self {
            engine_rpm: 1100.0,
            throttle: 0.0,
            brake: 0.0,
            speed_mps: 0.0,
            gear_idx: 2,
            wheel_speeds_kmh: [0.0; 4],
            wheel_grounded: [true; 4],
            wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
            interior_view: false,
            paused: false,
            camera_distance_m: 4.5,
            camera_cone_deg: 15.0,
            doppler_ratio: 1.0,
            source_pan: 0.0,
            wheel_pans: [-0.55, 0.55, -0.55, 0.55],
            source_azimuth_deg: f32::NAN,
            wheel_azimuths_deg: [f32::NAN; 4],
            has_turbo: false,
            all_wheels_offroad: false,
            door_open_l: false,
            door_open_r: false,
            wheel_surface_ids: [0; 4],
            wheel_bump_vel_mps: [0.0; 4],
        }
    }
}

#[inline]
fn sanitize_f32(v: f32, default: f32) -> f32 {
    if v.is_finite() { v } else { default }
}

/// Lock-free atomic bridge transferring continuous telemetry to the `cpal` callback.
///
/// Uses zero-`unsafe`, wait-free-reader even/odd seqlocks (`params_seq`, `mixer_gains_seq`,
/// `car_extras_seq`; Boehm 2012 §4 Release-fence/Acquire-fence atomic seqlock with producer-only
/// `Mutex<()>` write serialization) so concurrent `&self` writers cannot corrupt `seq` and the
/// RT audio thread never blocks, allocates, or observes cross-field torn reads.
struct AtomicVehicleParams {
    params_write_lock: Mutex<()>,
    mixer_gains_write_lock: Mutex<()>,
    car_extras_write_lock: Mutex<()>,
    params_seq: AtomicU64,
    mixer_gains_seq: AtomicU64,
    car_extras_seq: AtomicU64,
    engine_rpm: AtomicU32,
    throttle: AtomicU32,
    brake: AtomicU32,
    speed_mps: AtomicU32,
    boost_norm: AtomicU32,
    has_fmod_boost: AtomicBool,
    fmod_boost_norm: AtomicU32,
    wheel_speed_kmh: AtomicU32,
    /// Generation-tagged gear token `pack_reset_token(gen_num, gear_idx)` so RT callbacks never
    /// observe a stale pre-reset gear across any number of callbacks while a reset is in flight.
    gear_token: AtomicU64,
    camera_distance_m: AtomicU32,
    camera_cone_deg: AtomicU32,
    tyre_slip: AtomicU32,
    grounded_ratio: AtomicU32,
    scrape_intensity: AtomicU32,
    gear_grind_intensity: AtomicU32,
    gear_grind_pitch: AtomicU32,
    water_depth: AtomicU32,
    road_wetness: AtomicU32,
    rain_intensity: AtomicU32,
    wind_ambient: AtomicU32,
    crowd_level: AtomicU32,
    gravel_debris_rate: AtomicU32,
    wall_reflection_l: AtomicU32,
    wall_reflection_r: AtomicU32,
    refl_dist_l_m: AtomicU32,
    refl_dist_r_m: AtomicU32,
    has_dls_refl_distances: AtomicBool,
    doppler_ratio: AtomicU32,
    tv_cam_active: AtomicBool,
    heli_level: AtomicU32,
    heli_use_cockpit_clip: AtomicBool,
    dc_ambient_slot: AtomicU8,
    service_ambience_level: AtomicU32,
    source_pan: AtomicU32,
    surface_class: AtomicU8,
    interior_view: AtomicBool,
    music_mode: AtomicU8,
    vehicle_paused: AtomicBool,
    master_volume: AtomicU32,
    has_per_wheel_state: AtomicBool,
    wheel_speeds_kmh: [AtomicU32; 4],
    wheel_grounded: [AtomicBool; 4],
    wheel_surfaces: [AtomicU8; 4],
    wheel_slips: [AtomicU32; 4],
    wheel_normal_loads_n: [AtomicU32; 4],
    wheel_slip_vels_mps: [AtomicU32; 4],
    tarmac_skid_threshold: AtomicU32,
    loose_skid_threshold: AtomicU32,
    engine_min_rpm: AtomicU32,
    wheel_pans: [AtomicU32; 4],
    replay_track_idx: AtomicU16,
    starter_active: AtomicBool,
    engine_running: AtomicBool,
    door_detached_l: AtomicBool,
    door_detached_r: AtomicBool,
    all_wheels_offroad: AtomicBool,
    battery_health: AtomicU32,
    engine_cam_scale: AtomicU32,
    in_replay: AtomicBool,
    wheel_surface_ids: [AtomicU8; 4],
    wheel_bump_vel_mps: [AtomicU32; 4],
    is_rally_school: AtomicBool,
    has_turbo_telemetry: AtomicBool,
    turbo_omega_rad_s: AtomicU32,
    turbo_load: AtomicU32,
    has_trans_telemetry: AtomicBool,
    trans_omega_in_rad_s: AtomicU32,
    trans_omega_out_rad_s: AtomicU32,
    trans_teeth_1: AtomicU32,
    trans_teeth_2: AtomicU32,
    trans_torque_nm: AtomicU32,
    has_wheel_hub_speeds: AtomicBool,
    wheel_hub_speeds_mps: [AtomicU32; 4],
    source_azimuth_deg: AtomicU32,
    wheel_azimuths_deg: [AtomicU32; 4],
    cyl_firing_mask: AtomicU8,
    water_splash_flow: [AtomicU32; 4],
    stage_elapsed_s: AtomicU32,
    mixer_engine: AtomicU32,
    mixer_codriver: AtomicU32,
    mixer_effects: AtomicU32,
    mixer_music: AtomicU32,
    mixer_tyres: AtomicU32,
    mixer_replay_music: AtomicU32,
    force_in_car_sound: AtomicBool,
    radiator_leak_01: AtomicU32,
    wheel_broken_omega: [AtomicU32; 4],
    dogring_rattle_freq_hz: AtomicU32,
    dogring_rattle_vol: AtomicU32,
}

impl AtomicVehicleParams {
    fn new(init: AudioVehicleParams) -> Self {
        Self {
            params_write_lock: Mutex::new(()),
            mixer_gains_write_lock: Mutex::new(()),
            car_extras_write_lock: Mutex::new(()),
            params_seq: AtomicU64::new(0),
            mixer_gains_seq: AtomicU64::new(0),
            car_extras_seq: AtomicU64::new(0),
            engine_rpm: AtomicU32::new(init.engine_rpm.to_bits()),
            throttle: AtomicU32::new(init.throttle.to_bits()),
            brake: AtomicU32::new(init.brake.to_bits()),
            speed_mps: AtomicU32::new(init.speed_mps.to_bits()),
            boost_norm: AtomicU32::new(init.boost_norm.to_bits()),
            has_fmod_boost: AtomicBool::new(init.has_fmod_boost),
            fmod_boost_norm: AtomicU32::new(init.fmod_boost_norm.to_bits()),
            wheel_speed_kmh: AtomicU32::new(init.wheel_speed_kmh.to_bits()),
            gear_token: AtomicU64::new(pack_reset_token(0, init.gear_idx)),
            camera_distance_m: AtomicU32::new(init.camera_distance_m.to_bits()),
            camera_cone_deg: AtomicU32::new(init.camera_cone_deg.to_bits()),
            tyre_slip: AtomicU32::new(init.tyre_slip.to_bits()),
            grounded_ratio: AtomicU32::new(init.grounded_ratio.to_bits()),
            scrape_intensity: AtomicU32::new(init.scrape_intensity.to_bits()),
            gear_grind_intensity: AtomicU32::new(init.gear_grind_intensity.to_bits()),
            gear_grind_pitch: AtomicU32::new(init.gear_grind_pitch.to_bits()),
            water_depth: AtomicU32::new(init.water_depth.to_bits()),
            road_wetness: AtomicU32::new(init.road_wetness.to_bits()),
            rain_intensity: AtomicU32::new(init.rain_intensity.to_bits()),
            wind_ambient: AtomicU32::new(init.wind_ambient.to_bits()),
            crowd_level: AtomicU32::new(init.crowd_level.to_bits()),
            gravel_debris_rate: AtomicU32::new(init.gravel_debris_rate.to_bits()),
            wall_reflection_l: AtomicU32::new(init.wall_reflection_l.to_bits()),
            wall_reflection_r: AtomicU32::new(init.wall_reflection_r.to_bits()),
            refl_dist_l_m: AtomicU32::new(init.refl_dist_l_m.to_bits()),
            refl_dist_r_m: AtomicU32::new(init.refl_dist_r_m.to_bits()),
            has_dls_refl_distances: AtomicBool::new(init.has_dls_refl_distances),
            doppler_ratio: AtomicU32::new(init.doppler_ratio.to_bits()),
            tv_cam_active: AtomicBool::new(init.tv_cam_active),
            heli_level: AtomicU32::new(init.heli_level.to_bits()),
            heli_use_cockpit_clip: AtomicBool::new(init.heli_use_cockpit_clip),
            dc_ambient_slot: AtomicU8::new(init.dc_ambient_slot),
            service_ambience_level: AtomicU32::new(init.service_ambience_level.to_bits()),
            source_pan: AtomicU32::new(init.source_pan.to_bits()),
            surface_class: AtomicU8::new(init.surface_class as u8),
            interior_view: AtomicBool::new(init.interior_view),
            music_mode: AtomicU8::new(init.music_mode as u8),
            vehicle_paused: AtomicBool::new(init.vehicle_paused),
            master_volume: AtomicU32::new(init.master_volume.to_bits()),
            has_per_wheel_state: AtomicBool::new(init.has_per_wheel_state),
            wheel_speeds_kmh: init.wheel_speeds_kmh.map(|v| AtomicU32::new(v.to_bits())),
            wheel_grounded: init.wheel_grounded.map(AtomicBool::new),
            wheel_surfaces: init.wheel_surfaces.map(|s| AtomicU8::new(s as u8)),
            wheel_slips: init.wheel_slips.map(|v| AtomicU32::new(v.to_bits())),
            wheel_normal_loads_n: init
                .wheel_normal_loads_n
                .map(|v| AtomicU32::new(v.to_bits())),
            wheel_slip_vels_mps: init
                .wheel_slip_vels_mps
                .map(|v| AtomicU32::new(v.to_bits())),
            tarmac_skid_threshold: AtomicU32::new(init.tarmac_skid_threshold.to_bits()),
            loose_skid_threshold: AtomicU32::new(init.loose_skid_threshold.to_bits()),
            engine_min_rpm: AtomicU32::new(init.engine_min_rpm.to_bits()),
            wheel_pans: init.wheel_pans.map(|v| AtomicU32::new(v.to_bits())),
            replay_track_idx: AtomicU16::new(init.replay_track_idx),
            starter_active: AtomicBool::new(init.starter_active),
            engine_running: AtomicBool::new(init.engine_running),
            door_detached_l: AtomicBool::new(init.door_detached_l),
            door_detached_r: AtomicBool::new(init.door_detached_r),
            all_wheels_offroad: AtomicBool::new(init.all_wheels_offroad),
            battery_health: AtomicU32::new(init.battery_health.to_bits()),
            engine_cam_scale: AtomicU32::new(init.engine_cam_scale.to_bits()),
            in_replay: AtomicBool::new(init.in_replay),
            wheel_surface_ids: init.wheel_surface_ids.map(AtomicU8::new),
            wheel_bump_vel_mps: init.wheel_bump_vel_mps.map(|v| AtomicU32::new(v.to_bits())),
            is_rally_school: AtomicBool::new(init.is_rally_school),
            has_turbo_telemetry: AtomicBool::new(init.has_turbo_telemetry),
            turbo_omega_rad_s: AtomicU32::new(init.turbo_omega_rad_s.to_bits()),
            turbo_load: AtomicU32::new(init.turbo_load.to_bits()),
            has_trans_telemetry: AtomicBool::new(init.has_trans_telemetry),
            trans_omega_in_rad_s: AtomicU32::new(init.trans_omega_in_rad_s.to_bits()),
            trans_omega_out_rad_s: AtomicU32::new(init.trans_omega_out_rad_s.to_bits()),
            trans_teeth_1: AtomicU32::new(init.trans_teeth_1),
            trans_teeth_2: AtomicU32::new(init.trans_teeth_2),
            trans_torque_nm: AtomicU32::new(init.trans_torque_nm.to_bits()),
            has_wheel_hub_speeds: AtomicBool::new(init.has_wheel_hub_speeds),
            wheel_hub_speeds_mps: init
                .wheel_hub_speeds_mps
                .map(|v| AtomicU32::new(v.to_bits())),
            source_azimuth_deg: AtomicU32::new(init.source_azimuth_deg.to_bits()),
            wheel_azimuths_deg: init
                .wheel_azimuths_deg
                .map(|v| AtomicU32::new(v.to_bits())),
            cyl_firing_mask: AtomicU8::new(
                u8::from(init.cyl_firing[0])
                    | (u8::from(init.cyl_firing[1]) << 1)
                    | (u8::from(init.cyl_firing[2]) << 2)
                    | (u8::from(init.cyl_firing[3]) << 3),
            ),
            water_splash_flow: init
                .water_splash_flow
                .map(|v| AtomicU32::new(v.to_bits())),
            stage_elapsed_s: AtomicU32::new(init.stage_elapsed_s.to_bits()),
            mixer_engine: AtomicU32::new(1.0f32.to_bits()),
            mixer_codriver: AtomicU32::new(1.0f32.to_bits()),
            mixer_effects: AtomicU32::new(1.0f32.to_bits()),
            mixer_music: AtomicU32::new(1.0f32.to_bits()),
            mixer_tyres: AtomicU32::new(1.0f32.to_bits()),
            mixer_replay_music: AtomicU32::new(1.0f32.to_bits()),
            force_in_car_sound: AtomicBool::new(false),
            radiator_leak_01: AtomicU32::new(0.0f32.to_bits()),
            wheel_broken_omega: [
                AtomicU32::new(0.0f32.to_bits()),
                AtomicU32::new(0.0f32.to_bits()),
                AtomicU32::new(0.0f32.to_bits()),
                AtomicU32::new(0.0f32.to_bits()),
            ],
            dogring_rattle_freq_hz: AtomicU32::new(0.0f32.to_bits()),
            dogring_rattle_vol: AtomicU32::new(0.0f32.to_bits()),
        }
    }

    /// Executes a producer-serialized write transaction under an even/odd atomic seqlock
    /// (Boehm 2012 §4: odd `Relaxed` + `fence(Release)` before stores, even `Release` after).
    ///
    /// Serializes concurrent `&self` writers via a producer-only `Mutex<()>` (`R3-A3a-2`) while
    /// RT audio readers (`try_read_seqlock`) stay strictly wait-free and never touch the mutex.
    /// An RAII guard ensures `seq` always returns to an even value before unlocking.
    #[inline]
    fn write_seqlock(lock: &Mutex<()>, seq: &AtomicU64, write: impl FnOnce()) {
        struct SeqGuard<'a> {
            seq: &'a AtomicU64,
            even_next: u64,
        }
        impl Drop for SeqGuard<'_> {
            #[inline]
            fn drop(&mut self) {
                self.seq.store(self.even_next, Ordering::Release);
            }
        }
        let _writer = lock
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let s0 = seq.load(Ordering::Relaxed);
        seq.store(s0.wrapping_add(1), Ordering::Relaxed);
        std::sync::atomic::fence(Ordering::Release);
        let _guard = SeqGuard {
            seq,
            even_next: s0.wrapping_add(2),
        };
        write();
    }

    /// Wait-free bounded seqlock reader (`0` RT heap allocs, `0` blocking): returns `Some(T)`
    /// strictly when `seq` is even and unchanged across all field reads (`fence(Acquire)`).
    #[inline]
    fn try_read_seqlock<T>(seq: &AtomicU64, max_attempts: usize, mut read: impl FnMut() -> T) -> Option<T> {
        for _ in 0..max_attempts {
            let s1 = seq.load(Ordering::Acquire);
            if (s1 & 1) != 0 {
                std::hint::spin_loop();
                continue;
            }
            let val = read();
            std::sync::atomic::fence(Ordering::Acquire);
            let s2 = seq.load(Ordering::Relaxed);
            if s1 == s2 {
                return Some(val);
            }
            std::hint::spin_loop();
        }
        None
    }

    fn store_with_gen(&self, p: AudioVehicleParams, gen_num: u64) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.engine_rpm
                .store(sanitize_f32(p.engine_rpm, 1100.0).to_bits(), Ordering::Relaxed);
        self.throttle
            .store(sanitize_f32(p.throttle, 0.0).to_bits(), Ordering::Relaxed);
        self.brake
            .store(sanitize_f32(p.brake, 0.0).to_bits(), Ordering::Relaxed);
        self.speed_mps
            .store(sanitize_f32(p.speed_mps, 0.0).to_bits(), Ordering::Relaxed);
        self.boost_norm
            .store(sanitize_f32(p.boost_norm, 0.0).to_bits(), Ordering::Relaxed);
        self.has_fmod_boost
            .store(p.has_fmod_boost, Ordering::Relaxed);
        self.fmod_boost_norm
            .store(sanitize_f32(p.fmod_boost_norm, 0.0).to_bits(), Ordering::Relaxed);
        self.wheel_speed_kmh
            .store(sanitize_f32(p.wheel_speed_kmh, 0.0).to_bits(), Ordering::Relaxed);
        self.camera_distance_m.store(
            sanitize_f32(p.camera_distance_m, 4.5).to_bits(),
            Ordering::Relaxed,
        );
        self.camera_cone_deg.store(
            sanitize_f32(p.camera_cone_deg, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.tyre_slip
            .store(sanitize_f32(p.tyre_slip, 0.0).to_bits(), Ordering::Relaxed);
        self.grounded_ratio.store(
            sanitize_f32(p.grounded_ratio, 1.0).to_bits(),
            Ordering::Relaxed,
        );
        self.scrape_intensity.store(
            sanitize_f32(p.scrape_intensity, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.gear_grind_intensity.store(
            sanitize_f32(p.gear_grind_intensity, 0.0)
                .clamp(0.0, 1.0)
                .to_bits(),
            Ordering::Relaxed,
        );
        self.gear_grind_pitch.store(
            sanitize_f32(p.gear_grind_pitch, 1.0)
                .clamp(0.0, 2.0)
                .to_bits(),
            Ordering::Relaxed,
        );
        self.water_depth
            .store(sanitize_f32(p.water_depth, 0.0).to_bits(), Ordering::Relaxed);
        self.road_wetness
            .store(sanitize_f32(p.road_wetness, 0.0).to_bits(), Ordering::Relaxed);
        self.rain_intensity.store(
            sanitize_f32(p.rain_intensity, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.wind_ambient
            .store(sanitize_f32(p.wind_ambient, 0.0).to_bits(), Ordering::Relaxed);
        self.crowd_level
            .store(sanitize_f32(p.crowd_level, 0.0).to_bits(), Ordering::Relaxed);
        self.gravel_debris_rate.store(
            sanitize_f32(p.gravel_debris_rate, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.wall_reflection_l.store(
            sanitize_f32(p.wall_reflection_l, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.wall_reflection_r.store(
            sanitize_f32(p.wall_reflection_r, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.refl_dist_l_m.store(
            sanitize_f32(p.refl_dist_l_m, 5.78).to_bits(),
            Ordering::Relaxed,
        );
        self.refl_dist_r_m.store(
            sanitize_f32(p.refl_dist_r_m, 7.82).to_bits(),
            Ordering::Relaxed,
        );
        self.has_dls_refl_distances
            .store(p.has_dls_refl_distances, Ordering::Relaxed);
        self.doppler_ratio
            .store(sanitize_f32(p.doppler_ratio, 1.0).to_bits(), Ordering::Relaxed);
        self.tv_cam_active
            .store(p.tv_cam_active, Ordering::Relaxed);
        self.heli_level
            .store(sanitize_f32(p.heli_level, 0.0).to_bits(), Ordering::Relaxed);
        self.heli_use_cockpit_clip
            .store(p.heli_use_cockpit_clip, Ordering::Relaxed);
        self.dc_ambient_slot
            .store(p.dc_ambient_slot, Ordering::Relaxed);
        self.service_ambience_level.store(
            sanitize_f32(p.service_ambience_level, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.source_pan
            .store(sanitize_f32(p.source_pan, 0.0).to_bits(), Ordering::Relaxed);
        self.surface_class
            .store(p.surface_class as u8, Ordering::Relaxed);
        self.interior_view
            .store(p.interior_view, Ordering::Relaxed);
        self.music_mode
            .store(p.music_mode as u8, Ordering::Relaxed);
        self.vehicle_paused
            .store(p.vehicle_paused, Ordering::Relaxed);
        self.master_volume.store(
            sanitize_f32(p.master_volume, 0.85).to_bits(),
            Ordering::Relaxed,
        );
        self.has_per_wheel_state
            .store(p.has_per_wheel_state, Ordering::Relaxed);
        const DEFAULT_WHEEL_PAN: [f32; 4] = [-0.55, 0.55, -0.55, 0.55];
        for (wi, &def_pan) in DEFAULT_WHEEL_PAN.iter().enumerate() {
            self.wheel_speeds_kmh[wi].store(
                sanitize_f32(p.wheel_speeds_kmh[wi], 0.0).to_bits(),
                Ordering::Relaxed,
            );
            self.wheel_grounded[wi].store(p.wheel_grounded[wi], Ordering::Relaxed);
            self.wheel_surfaces[wi].store(p.wheel_surfaces[wi] as u8, Ordering::Relaxed);
            self.wheel_slips[wi].store(
                sanitize_f32(p.wheel_slips[wi], 0.0).to_bits(),
                Ordering::Relaxed,
            );
            self.wheel_normal_loads_n[wi].store(
                sanitize_f32(p.wheel_normal_loads_n[wi], 3200.0).to_bits(),
                Ordering::Relaxed,
            );
            self.wheel_slip_vels_mps[wi].store(
                sanitize_f32(p.wheel_slip_vels_mps[wi], 0.0).to_bits(),
                Ordering::Relaxed,
            );
            self.wheel_pans[wi].store(
                sanitize_f32(p.wheel_pans[wi], def_pan).to_bits(),
                Ordering::Relaxed,
            );
        }
        self.tarmac_skid_threshold.store(
            sanitize_f32(
                p.tarmac_skid_threshold,
                rbr_formats::ini::DEFAULT_NGP_SKID_SOUND_THRESHOLD,
            )
            .to_bits(),
            Ordering::Relaxed,
        );
        self.loose_skid_threshold.store(
            sanitize_f32(
                p.loose_skid_threshold,
                rbr_formats::ini::DEFAULT_NGP_SKID_SOUND_THRESHOLD,
            )
            .to_bits(),
            Ordering::Relaxed,
        );
        self.engine_min_rpm.store(
            sanitize_f32(p.engine_min_rpm, 500.0).to_bits(),
            Ordering::Relaxed,
        );
        self.replay_track_idx
            .store(p.replay_track_idx, Ordering::Relaxed);
        self.starter_active
            .store(p.starter_active, Ordering::Relaxed);
        self.engine_running
            .store(p.engine_running, Ordering::Relaxed);
        self.door_detached_l
            .store(p.door_detached_l, Ordering::Relaxed);
        self.door_detached_r
            .store(p.door_detached_r, Ordering::Relaxed);
        self.all_wheels_offroad
            .store(p.all_wheels_offroad, Ordering::Relaxed);
        self.battery_health.store(
            sanitize_f32(p.battery_health, 1.0).to_bits(),
            Ordering::Relaxed,
        );
        self.engine_cam_scale.store(
            sanitize_f32(p.engine_cam_scale, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.in_replay.store(p.in_replay, Ordering::Relaxed);
        for wi in 0..4 {
            self.wheel_surface_ids[wi].store(p.wheel_surface_ids[wi], Ordering::Relaxed);
            self.wheel_bump_vel_mps[wi].store(
                sanitize_f32(p.wheel_bump_vel_mps[wi], 0.0).to_bits(),
                Ordering::Relaxed,
            );
        }
        self.is_rally_school
            .store(p.is_rally_school, Ordering::Relaxed);
        self.has_turbo_telemetry
            .store(p.has_turbo_telemetry, Ordering::Relaxed);
        self.turbo_omega_rad_s.store(
            sanitize_f32(p.turbo_omega_rad_s, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.turbo_load
            .store(sanitize_f32(p.turbo_load, 0.0).to_bits(), Ordering::Relaxed);
        self.has_trans_telemetry
            .store(p.has_trans_telemetry, Ordering::Relaxed);
        self.trans_omega_in_rad_s.store(
            sanitize_f32(p.trans_omega_in_rad_s, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.trans_omega_out_rad_s.store(
            sanitize_f32(p.trans_omega_out_rad_s, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.trans_teeth_1
            .store(p.trans_teeth_1, Ordering::Relaxed);
        self.trans_teeth_2
            .store(p.trans_teeth_2, Ordering::Relaxed);
        self.trans_torque_nm.store(
            sanitize_f32(p.trans_torque_nm, 0.0).to_bits(),
            Ordering::Relaxed,
        );
        self.has_wheel_hub_speeds
            .store(p.has_wheel_hub_speeds, Ordering::Relaxed);
        for wi in 0..4 {
            self.wheel_hub_speeds_mps[wi].store(
                sanitize_f32(p.wheel_hub_speeds_mps[wi], 0.0).to_bits(),
                Ordering::Relaxed,
            );
            self.wheel_azimuths_deg[wi]
                .store(p.wheel_azimuths_deg[wi].to_bits(), Ordering::Relaxed);
            self.water_splash_flow[wi].store(
                sanitize_f32(p.water_splash_flow[wi], 0.0).clamp(0.0, 1.0).to_bits(),
                Ordering::Relaxed,
            );
        }
        self.source_azimuth_deg
            .store(p.source_azimuth_deg.to_bits(), Ordering::Relaxed);
        let cyl_mask = u8::from(p.cyl_firing[0])
            | (u8::from(p.cyl_firing[1]) << 1)
            | (u8::from(p.cyl_firing[2]) << 2)
            | (u8::from(p.cyl_firing[3]) << 3);
        self.cyl_firing_mask.store(cyl_mask, Ordering::Relaxed);
        self.stage_elapsed_s.store(
            sanitize_f32(p.stage_elapsed_s, 0.0).max(0.0).to_bits(),
            Ordering::Relaxed,
        );
        // `R1-A3a-1` / `R2-A3a-1`: Publish `gear_token` inside the seqlock right before closing
        // `params_seq` (`Release`) so RT readers observe a strictly tear-free snapshot.
        self.gear_token
            .store(pack_reset_token(gen_num, p.gear_idx), Ordering::Release);
        });
    }

    fn set_master_volume(&self, vol: f32) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.master_volume
                .store(sanitize_f32(vol, 0.0).to_bits(), Ordering::Relaxed);
        });
    }

    fn set_engine_min_rpm(&self, min_rpm: f32) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.engine_min_rpm
                .store(min_rpm.to_bits(), Ordering::Relaxed);
        });
    }

    fn set_engine_cam_scale(&self, scale: f32) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.engine_cam_scale
                .store(scale.to_bits(), Ordering::Relaxed);
        });
    }

    fn set_is_rally_school(&self, is_school: bool) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.is_rally_school.store(is_school, Ordering::Relaxed);
        });
    }

    fn set_stage_elapsed_s(&self, elapsed_s: f32) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.stage_elapsed_s.store(
                sanitize_f32(elapsed_s, 0.0).max(0.0).to_bits(),
                Ordering::Relaxed,
            );
        });
    }

    fn set_dc_ambient_slot(&self, slot: u8) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.dc_ambient_slot.store(slot, Ordering::Relaxed);
        });
    }

    fn set_in_replay(&self, in_replay: bool) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.in_replay.store(in_replay, Ordering::Relaxed);
        });
    }

    fn set_mixer_gains(&self, gains: AudioMixerGains) {
        let g = gains.sanitized();
        Self::write_seqlock(&self.mixer_gains_write_lock, &self.mixer_gains_seq, || {
            self.mixer_engine.store(g.engine.to_bits(), Ordering::Relaxed);
            self.mixer_codriver.store(g.codriver.to_bits(), Ordering::Relaxed);
            self.mixer_effects.store(g.effects.to_bits(), Ordering::Relaxed);
            self.mixer_music.store(g.music.to_bits(), Ordering::Relaxed);
            self.mixer_tyres.store(g.tyres.to_bits(), Ordering::Relaxed);
            self.mixer_replay_music
                .store(g.replay_music.to_bits(), Ordering::Relaxed);
            self.force_in_car_sound
                .store(g.force_in_car_sound, Ordering::Relaxed);
        });
    }

    fn try_load_mixer_gains(&self) -> Option<AudioMixerGains> {
        Self::try_read_seqlock(&self.mixer_gains_seq, 8, || {
            AudioMixerGains {
                engine: f32::from_bits(self.mixer_engine.load(Ordering::Relaxed)),
                codriver: f32::from_bits(self.mixer_codriver.load(Ordering::Relaxed)),
                effects: f32::from_bits(self.mixer_effects.load(Ordering::Relaxed)),
                music: f32::from_bits(self.mixer_music.load(Ordering::Relaxed)),
                tyres: f32::from_bits(self.mixer_tyres.load(Ordering::Relaxed)),
                replay_music: f32::from_bits(self.mixer_replay_music.load(Ordering::Relaxed)),
                force_in_car_sound: self.force_in_car_sound.load(Ordering::Relaxed),
            }
            .sanitized()
        })
    }

    fn load_mixer_gains(&self) -> AudioMixerGains {
        loop {
            if let Some(g) = self.try_load_mixer_gains() {
                return g;
            }
        }
    }

    fn set_car_extras(&self, extras: CarAudioExtras) {
        let e = extras.sanitized();
        Self::write_seqlock(&self.car_extras_write_lock, &self.car_extras_seq, || {
            self.radiator_leak_01
                .store(e.radiator_leak_01.to_bits(), Ordering::Relaxed);
            for (dst, &w) in self.wheel_broken_omega.iter().zip(&e.wheel_broken_omega) {
                dst.store(w.to_bits(), Ordering::Relaxed);
            }
            self.dogring_rattle_freq_hz
                .store(e.dogring_rattle_freq_hz.to_bits(), Ordering::Relaxed);
            self.dogring_rattle_vol
                .store(e.dogring_rattle_vol.to_bits(), Ordering::Relaxed);
        });
    }

    fn try_load_car_extras(&self) -> Option<CarAudioExtras> {
        Self::try_read_seqlock(&self.car_extras_seq, 8, || {
            CarAudioExtras {
                radiator_leak_01: f32::from_bits(self.radiator_leak_01.load(Ordering::Relaxed)),
                wheel_broken_omega: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_broken_omega[i].load(Ordering::Relaxed))
                }),
                dogring_rattle_freq_hz: f32::from_bits(
                    self.dogring_rattle_freq_hz.load(Ordering::Relaxed),
                ),
                dogring_rattle_vol: f32::from_bits(self.dogring_rattle_vol.load(Ordering::Relaxed)),
            }
            .sanitized()
        })
    }

    #[cfg(test)]
    fn load_car_extras(&self) -> CarAudioExtras {
        loop {
            if let Some(e) = self.try_load_car_extras() {
                return e;
            }
        }
    }

    fn set_music_mode(&self, mode: MusicMode) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.music_mode.store(mode as u8, Ordering::Relaxed);
        });
    }

    fn set_service_ambience_level(&self, level: f32) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.service_ambience_level.store(
                sanitize_f32(level, 0.0).clamp(0.0, 1.0).to_bits(),
                Ordering::Relaxed,
            );
        });
    }

    fn set_replay_track_idx(&self, idx: u16) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.replay_track_idx.store(idx, Ordering::Relaxed);
        });
    }

    fn set_vehicle_paused(&self, paused: bool) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.vehicle_paused.store(paused, Ordering::Relaxed);
        });
    }

    fn store_gear_token(&self, tok: u64) {
        Self::write_seqlock(&self.params_write_lock, &self.params_seq, || {
            self.gear_token.store(tok, Ordering::Release);
        });
    }

    fn store_gear_with_gen(&self, gen_num: u64, gear_idx: i32) {
        self.store_gear_token(pack_reset_token(gen_num, gear_idx));
    }

    fn load_gear(&self) -> i32 {
        unpack_reset_token(self.gear_token.load(Ordering::Acquire)).1
    }

    fn read_params_raw(&self) -> (AudioVehicleParams, u64) {
        let (param_gen, gear_idx) = unpack_reset_token(self.gear_token.load(Ordering::Acquire));
        let surface_class = SurfaceAudioClass::from_u8(self.surface_class.load(Ordering::Relaxed));
        let music_mode = match self.music_mode.load(Ordering::Relaxed) {
            1 => MusicMode::Frontend,
            2 => MusicMode::ServicePark,
            3 => MusicMode::Replay,
            _ => MusicMode::Off,
        };
        (
            AudioVehicleParams {
                engine_rpm: f32::from_bits(self.engine_rpm.load(Ordering::Relaxed)),
                throttle: f32::from_bits(self.throttle.load(Ordering::Relaxed)),
                brake: f32::from_bits(self.brake.load(Ordering::Relaxed)),
                speed_mps: f32::from_bits(self.speed_mps.load(Ordering::Relaxed)),
                boost_norm: f32::from_bits(self.boost_norm.load(Ordering::Relaxed)),
                has_fmod_boost: self.has_fmod_boost.load(Ordering::Relaxed),
                fmod_boost_norm: f32::from_bits(self.fmod_boost_norm.load(Ordering::Relaxed)),
                wheel_speed_kmh: f32::from_bits(self.wheel_speed_kmh.load(Ordering::Relaxed)),
                gear_idx,
                camera_distance_m: f32::from_bits(self.camera_distance_m.load(Ordering::Relaxed)),
                camera_cone_deg: f32::from_bits(self.camera_cone_deg.load(Ordering::Relaxed)),
                tyre_slip: f32::from_bits(self.tyre_slip.load(Ordering::Relaxed)),
                grounded_ratio: f32::from_bits(self.grounded_ratio.load(Ordering::Relaxed)),
                scrape_intensity: f32::from_bits(self.scrape_intensity.load(Ordering::Relaxed)),
                gear_grind_intensity: f32::from_bits(
                    self.gear_grind_intensity.load(Ordering::Relaxed),
                ),
                gear_grind_pitch: f32::from_bits(self.gear_grind_pitch.load(Ordering::Relaxed)),
                water_depth: f32::from_bits(self.water_depth.load(Ordering::Relaxed)),
                road_wetness: f32::from_bits(self.road_wetness.load(Ordering::Relaxed)),
                rain_intensity: f32::from_bits(self.rain_intensity.load(Ordering::Relaxed)),
                wind_ambient: f32::from_bits(self.wind_ambient.load(Ordering::Relaxed)),
                crowd_level: f32::from_bits(self.crowd_level.load(Ordering::Relaxed)),
                gravel_debris_rate: f32::from_bits(self.gravel_debris_rate.load(Ordering::Relaxed)),
                wall_reflection_l: f32::from_bits(self.wall_reflection_l.load(Ordering::Relaxed)),
                wall_reflection_r: f32::from_bits(self.wall_reflection_r.load(Ordering::Relaxed)),
                refl_dist_l_m: f32::from_bits(self.refl_dist_l_m.load(Ordering::Relaxed)),
                refl_dist_r_m: f32::from_bits(self.refl_dist_r_m.load(Ordering::Relaxed)),
                has_dls_refl_distances: self.has_dls_refl_distances.load(Ordering::Relaxed),
                doppler_ratio: f32::from_bits(self.doppler_ratio.load(Ordering::Relaxed)),
                tv_cam_active: self.tv_cam_active.load(Ordering::Relaxed),
                heli_level: f32::from_bits(self.heli_level.load(Ordering::Relaxed)),
                heli_use_cockpit_clip: self.heli_use_cockpit_clip.load(Ordering::Relaxed),
                dc_ambient_slot: self.dc_ambient_slot.load(Ordering::Relaxed),
                service_ambience_level: f32::from_bits(
                    self.service_ambience_level.load(Ordering::Relaxed),
                ),
                source_pan: f32::from_bits(self.source_pan.load(Ordering::Relaxed)),
                surface_class,
                interior_view: self.interior_view.load(Ordering::Relaxed),
                music_mode,
                vehicle_paused: self.vehicle_paused.load(Ordering::Relaxed),
                master_volume: f32::from_bits(self.master_volume.load(Ordering::Relaxed)),
                has_per_wheel_state: self.has_per_wheel_state.load(Ordering::Relaxed),
                wheel_speeds_kmh: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_speeds_kmh[i].load(Ordering::Relaxed))
                }),
                wheel_grounded: std::array::from_fn(|i| {
                    self.wheel_grounded[i].load(Ordering::Relaxed)
                }),
                wheel_surfaces: std::array::from_fn(|i| {
                    SurfaceAudioClass::from_u8(self.wheel_surfaces[i].load(Ordering::Relaxed))
                }),
                wheel_slips: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_slips[i].load(Ordering::Relaxed))
                }),
                wheel_normal_loads_n: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_normal_loads_n[i].load(Ordering::Relaxed))
                }),
                wheel_slip_vels_mps: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_slip_vels_mps[i].load(Ordering::Relaxed))
                }),
                tarmac_skid_threshold: f32::from_bits(
                    self.tarmac_skid_threshold.load(Ordering::Relaxed),
                ),
                loose_skid_threshold: f32::from_bits(
                    self.loose_skid_threshold.load(Ordering::Relaxed),
                ),
                engine_min_rpm: f32::from_bits(self.engine_min_rpm.load(Ordering::Relaxed)),
                wheel_pans: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_pans[i].load(Ordering::Relaxed))
                }),
                replay_track_idx: self.replay_track_idx.load(Ordering::Relaxed),
                starter_active: self.starter_active.load(Ordering::Relaxed),
                engine_running: self.engine_running.load(Ordering::Relaxed),
                door_detached_l: self.door_detached_l.load(Ordering::Relaxed),
                door_detached_r: self.door_detached_r.load(Ordering::Relaxed),
                all_wheels_offroad: self.all_wheels_offroad.load(Ordering::Relaxed),
                battery_health: f32::from_bits(self.battery_health.load(Ordering::Relaxed)),
                engine_cam_scale: f32::from_bits(self.engine_cam_scale.load(Ordering::Relaxed)),
                in_replay: self.in_replay.load(Ordering::Relaxed),
                wheel_surface_ids: std::array::from_fn(|i| {
                    self.wheel_surface_ids[i].load(Ordering::Relaxed)
                }),
                wheel_bump_vel_mps: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_bump_vel_mps[i].load(Ordering::Relaxed))
                }),
                is_rally_school: self.is_rally_school.load(Ordering::Relaxed),
                has_turbo_telemetry: self.has_turbo_telemetry.load(Ordering::Relaxed),
                turbo_omega_rad_s: f32::from_bits(self.turbo_omega_rad_s.load(Ordering::Relaxed)),
                turbo_load: f32::from_bits(self.turbo_load.load(Ordering::Relaxed)),
                has_trans_telemetry: self.has_trans_telemetry.load(Ordering::Relaxed),
                trans_omega_in_rad_s: f32::from_bits(
                    self.trans_omega_in_rad_s.load(Ordering::Relaxed),
                ),
                trans_omega_out_rad_s: f32::from_bits(
                    self.trans_omega_out_rad_s.load(Ordering::Relaxed),
                ),
                trans_teeth_1: self.trans_teeth_1.load(Ordering::Relaxed),
                trans_teeth_2: self.trans_teeth_2.load(Ordering::Relaxed),
                trans_torque_nm: f32::from_bits(self.trans_torque_nm.load(Ordering::Relaxed)),
                has_wheel_hub_speeds: self.has_wheel_hub_speeds.load(Ordering::Relaxed),
                wheel_hub_speeds_mps: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_hub_speeds_mps[i].load(Ordering::Relaxed))
                }),
                source_azimuth_deg: f32::from_bits(self.source_azimuth_deg.load(Ordering::Relaxed)),
                wheel_azimuths_deg: std::array::from_fn(|i| {
                    f32::from_bits(self.wheel_azimuths_deg[i].load(Ordering::Relaxed))
                }),
                cyl_firing: {
                    let m = self.cyl_firing_mask.load(Ordering::Relaxed);
                    [
                        (m & 1) != 0,
                        (m & 2) != 0,
                        (m & 4) != 0,
                        (m & 8) != 0,
                    ]
                },
                water_splash_flow: std::array::from_fn(|i| {
                    f32::from_bits(self.water_splash_flow[i].load(Ordering::Relaxed))
                }),
                stage_elapsed_s: f32::from_bits(self.stage_elapsed_s.load(Ordering::Relaxed)),
            },
            param_gen,
        )
    }

    fn try_load_with_gen(&self) -> Option<(AudioVehicleParams, u64)> {
        Self::try_read_seqlock(&self.params_seq, 8, || self.read_params_raw())
    }

    #[cfg(test)]
    fn load_with_gen(&self) -> (AudioVehicleParams, u64) {
        loop {
            if let Some(snap) = self.try_load_with_gen() {
                return snap;
            }
        }
    }
}

/// Bounded scalar RT command (contains NO heap `Vec` payloads to allocate/free on the RT thread).
enum AudioCommand {
    PlayOneShot {
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        bus: VoiceBus,
        exterior_origin: bool,
        distance_bus: DistanceBus,
        svf_cutoff_hz: f32,
    },
    EnqueueCodriverClip(Arc<AudioClip>),
    EnqueueSpeechClip {
        clip: Arc<AudioClip>,
        priority: SpeechPriority,
        gain: f32,
        purge_queue: bool,
    },
    PlayImpactReaction {
        clip: Arc<AudioClip>,
        gain: f32,
    },
    ClearCodriverQueue,
    EnqueueCodriverPreviewClip(Arc<AudioClip>),
    ClearCodriverPreviewQueue,
    TriggerFmodBackfire {
        interior: bool,
        intensity: f32,
        throttle: f32,
        draw: f32,
    },
    TriggerFmodBlowoff {
        interior: bool,
        intensity: f32,
        draw: f32,
    },
    TriggerExhaustPopSequence {
        seed: u8,
    },
}

impl AudioCommand {
    #[inline]
    fn is_ui(&self) -> bool {
        matches!(
            self,
            Self::PlayOneShot {
                bus: VoiceBus::Ui,
                ..
            } | Self::EnqueueCodriverPreviewClip(_)
                | Self::ClearCodriverPreviewQueue
        )
    }

    #[inline]
    fn owns_clip(&self) -> bool {
        matches!(
            self,
            Self::PlayOneShot { .. }
                | Self::EnqueueCodriverClip(_)
                | Self::EnqueueSpeechClip { .. }
                | Self::PlayImpactReaction { .. }
                | Self::EnqueueCodriverPreviewClip(_)
        )
    }

    #[inline]
    fn into_clip(self) -> Option<Arc<AudioClip>> {
        match self {
            Self::PlayOneShot { clip, .. }
            | Self::EnqueueCodriverClip(clip)
            | Self::EnqueueSpeechClip { clip, .. }
            | Self::PlayImpactReaction { clip, .. }
            | Self::EnqueueCodriverPreviewClip(clip) => Some(clip),
            Self::ClearCodriverQueue
            | Self::ClearCodriverPreviewQueue
            | Self::TriggerFmodBackfire { .. }
            | Self::TriggerFmodBlowoff { .. }
            | Self::TriggerExhaustPopSequence { .. } => None,
        }
    }
}

const RESET_GEN_MASK: u64 = (1u64 << 48) - 1;

#[inline]
fn pack_reset_token(gen_num: u64, gear_idx: i32) -> u64 {
    let g16 = gear_idx.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16 as u16;
    ((gen_num & RESET_GEN_MASK) << 16) | u64::from(g16)
}

#[inline]
fn unpack_reset_token(token: u64) -> (u64, i32) {
    let gen_num = token >> 16;
    let gear_idx = i32::from(token as u16 as i16);
    (gen_num, gear_idx)
}

struct MailboxInner {
    queue: VecDeque<(u64, AudioCommand)>,
    retired: Vec<Arc<AudioClip>>,
    current_generation: u64,
    reset_gear_idx: i32,
}

/// Bounded RT mailbox with generation-ordered stage reset and off-thread clip retirement.
struct AudioMailbox {
    inner: Mutex<MailboxInner>,
    /// Single atomic `(generation << 16) | (reset_gear_idx as i16 as u16)` token published
    /// strictly while holding `inner` BEFORE updating `shared_params.gear_idx` (Release), so
    /// RT callbacks can never observe a post-reset gear before observing the reset token or
    /// reset FMOD `last_gear_idx` against a stale pre-reset gear.
    reset_token: AtomicU64,
    applied_reset_generation: AtomicU64,
}

impl AudioMailbox {
    fn new() -> Self {
        let mb = Self {
            inner: Mutex::new(MailboxInner {
                queue: VecDeque::with_capacity(MAX_PENDING_COMMANDS),
                retired: Vec::with_capacity(MAX_MAILBOX_RETIRED),
                current_generation: 0,
                reset_gear_idx: 1,
            }),
            reset_token: AtomicU64::new(pack_reset_token(0, 1)),
            applied_reset_generation: AtomicU64::new(0),
        };
        // Pre-initialize std::sync::Mutex lazy OnceBox off the RT thread (macOS allocates 64 B on first lock).
        drop(mb.inner.lock());
        mb
    }

    /// Producer-side enqueue: reclaims retired clips on the main thread, stamps the current
    /// generation, and enforces the strict `MAX_PENDING_COMMANDS` backlog cap.
    fn push_bounded(&self, cmd: AudioCommand) {
        let mut to_drop: Vec<Arc<AudioClip>> = Vec::new();
        if let Ok(mut inner) = self.inner.lock() {
            if !inner.retired.is_empty() {
                to_drop.append(&mut inner.retired);
            }
            if inner.queue.len() >= MAX_PENDING_COMMANDS {
                // Evict oldest Stage command first; preserve UI commands where possible.
                let drop_idx = inner
                    .queue
                    .iter()
                    .position(|(_, c)| !c.is_ui())
                    .unwrap_or(0);
                if let Some((_, evicted)) = inner.queue.remove(drop_idx)
                    && let Some(clip) = evicted.into_clip()
                {
                    to_drop.push(clip);
                }
            }
            let cmd_gen = inner.current_generation;
            inner.queue.push_back((cmd_gen, cmd));
        }
        drop(to_drop);
    }

    /// Purges queued co-driver clips off the RT thread and schedules an RT-safe
    /// [`AudioCommand::ClearCodriverQueue`] to silence any currently speaking clip.
    fn clear_codriver_queue(&self) {
        let mut to_drop: Vec<Arc<AudioClip>> = Vec::new();
        if let Ok(mut inner) = self.inner.lock() {
            if !inner.retired.is_empty() {
                to_drop.append(&mut inner.retired);
            }
            let mut kept = VecDeque::with_capacity(MAX_PENDING_COMMANDS);
            while let Some((cmd_gen, cmd)) = inner.queue.pop_front() {
                if matches!(
                    cmd,
                    AudioCommand::EnqueueCodriverClip(_)
                        | AudioCommand::EnqueueSpeechClip { .. }
                        | AudioCommand::ClearCodriverQueue
                ) {
                    if let Some(clip) = cmd.into_clip() {
                        to_drop.push(clip);
                    }
                } else {
                    kept.push_back((cmd_gen, cmd));
                }
            }
            inner.queue = kept;
            if inner.queue.len() >= MAX_PENDING_COMMANDS {
                let drop_idx = inner
                    .queue
                    .iter()
                    .position(|(_, c)| !c.is_ui())
                    .unwrap_or(0);
                if let Some((_, evicted)) = inner.queue.remove(drop_idx)
                    && let Some(clip) = evicted.into_clip()
                {
                    to_drop.push(clip);
                }
            }
            let cmd_gen = inner.current_generation;
            inner
                .queue
                .push_back((cmd_gen, AudioCommand::ClearCodriverQueue));
        }
        drop(to_drop);
    }

    /// Purges queued UI co-driver preview clips off the RT thread and schedules an RT-safe
    /// [`AudioCommand::ClearCodriverPreviewQueue`] to silence any active audition clip.
    fn clear_codriver_preview_queue(&self) {
        let mut to_drop: Vec<Arc<AudioClip>> = Vec::new();
        if let Ok(mut inner) = self.inner.lock() {
            if !inner.retired.is_empty() {
                to_drop.append(&mut inner.retired);
            }
            let mut kept = VecDeque::with_capacity(MAX_PENDING_COMMANDS);
            while let Some((cmd_gen, cmd)) = inner.queue.pop_front() {
                if matches!(
                    cmd,
                    AudioCommand::EnqueueCodriverPreviewClip(_)
                        | AudioCommand::ClearCodriverPreviewQueue
                ) {
                    if let Some(clip) = cmd.into_clip() {
                        to_drop.push(clip);
                    }
                } else {
                    kept.push_back((cmd_gen, cmd));
                }
            }
            inner.queue = kept;
            if inner.queue.len() >= MAX_PENDING_COMMANDS {
                let drop_idx = inner
                    .queue
                    .iter()
                    .position(|(_, c)| !c.is_ui())
                    .unwrap_or(0);
                if let Some((_, evicted)) = inner.queue.remove(drop_idx)
                    && let Some(clip) = evicted.into_clip()
                {
                    to_drop.push(clip);
                }
            }
            let cmd_gen = inner.current_generation;
            inner
                .queue
                .push_back((cmd_gen, AudioCommand::ClearCodriverPreviewQueue));
        }
        drop(to_drop);
    }

    #[inline]
    fn current_generation(&self) -> u64 {
        unpack_reset_token(self.reset_token.load(Ordering::Acquire)).0
    }

    /// Producer-side stage reset: locks `inner`, advances generation, purges ALL pre-reset
    /// Stage/CoDriver commands, publishes `(new_gen, gear_idx)` atomically via `reset_token`,
    /// and tags `shared_params.gear_token` with `(new_gen, gear_idx)` (Release) before unlocking.
    fn request_stage_reset_with_gear(&self, gear_idx: i32, shared_params: &AtomicVehicleParams) {
        let mut to_drop: Vec<Arc<AudioClip>> = Vec::new();
        if let Ok(mut inner) = self.inner.lock() {
            if !inner.retired.is_empty() {
                to_drop.append(&mut inner.retired);
            }
            let mut next_gen = inner.current_generation.wrapping_add(1) & RESET_GEN_MASK;
            if next_gen == 0 {
                next_gen = 1;
            }
            inner.current_generation = next_gen;
            inner.reset_gear_idx = gear_idx;
            let mut kept = VecDeque::with_capacity(MAX_PENDING_COMMANDS);
            while let Some((cmd_gen, cmd)) = inner.queue.pop_front() {
                if cmd.is_ui() {
                    kept.push_back((cmd_gen, cmd));
                } else if let Some(clip) = cmd.into_clip() {
                    to_drop.push(clip);
                }
            }
            inner.queue = kept;
            let tok = pack_reset_token(next_gen, gear_idx);
            self.reset_token.store(tok, Ordering::Release);
            shared_params.store_gear_token(tok);
        } else {
            // Poison fallback: advance generation & publish destination gear atomically.
            let (prev_gen, _) = unpack_reset_token(self.reset_token.load(Ordering::Acquire));
            let mut next_gen = prev_gen.wrapping_add(1) & RESET_GEN_MASK;
            if next_gen == 0 {
                next_gen = 1;
            }
            let tok = pack_reset_token(next_gen, gear_idx);
            self.reset_token.store(tok, Ordering::Release);
            shared_params.store_gear_token(tok);
        }
        drop(to_drop);
    }

    fn pending_len(&self) -> usize {
        self.inner.lock().map_or(0, |i| i.queue.len())
    }

    /// Reclaims any retired clips on the main thread (drops `Arc`s off the RT thread).
    fn reclaim_off_thread(&self) {
        let mut to_drop: Vec<Arc<AudioClip>> = Vec::new();
        if let Ok(mut inner) = self.inner.lock() {
            to_drop.append(&mut inner.retired);
        }
        drop(to_drop);
    }

    /// Non-blocking off-thread retirement reclamation called on continuous telemetry updates so
    /// retirement never stalls during quiet/command-free driving intervals.
    fn try_reclaim_off_thread(&self) {
        let mut to_drop: Vec<Arc<AudioClip>> = Vec::new();
        if let Ok(mut inner) = self.inner.try_lock()
            && !inner.retired.is_empty()
        {
            to_drop.append(&mut inner.retired);
        }
        drop(to_drop);
    }
}

/// RT-safe synchronization step called inside the audio callback (zero allocations/frees,
/// generation-ordered reset carrying destination gear, and guaranteed retirement headroom).
pub(crate) fn sync_mixer_inputs(
    mixer: &mut MixerState,
    shared_params: &AtomicVehicleParams,
    mailbox: &AudioMailbox,
) {
    // 1. Load generation-tagged `shared_params` (wait-free seqlock) BEFORE `reset_token` (Acquire).
    //    Because `request_stage_reset_with_gear` writes `reset_token` BEFORE `shared_params.gear_token`
    //    (Release), any callback observing a post-reset `gear_token` observes `target_gen`, AND any
    //    number of callbacks running while the producer is paused between `reset_token` and
    //    `gear_token` see `param_gen != applied_gen` and hold `target_gear` with zero false shifts!
    //    If a concurrent write is in flight during all bounded seqlock attempts (`None`), retain
    //    the previous tear-free `mixer.params`/`mixer_gains`/`car_extras` without blocking RT audio.
    let maybe_params = shared_params.try_load_with_gen();
    if let Some(gains) = shared_params.try_load_mixer_gains() {
        mixer.mixer_gains = gains;
    }
    if let Some(extras) = shared_params.try_load_car_extras() {
        mixer.car_extras = extras;
    }
    let mut applied_gen = mailbox.applied_reset_generation.load(Ordering::Relaxed);
    let (target_gen, target_gear) = unpack_reset_token(mailbox.reset_token.load(Ordering::Acquire));
    if target_gen != applied_gen {
        if let Some((mut params, _)) = maybe_params {
            params.gear_idx = target_gear;
            mixer.set_params(params);
        }
        mixer.reset_stage_state_with_gear(target_gear);
        applied_gen = target_gen;
        mailbox
            .applied_reset_generation
            .store(applied_gen, Ordering::Release);
    } else if let Some((mut params, param_gen)) = maybe_params {
        if param_gen != applied_gen {
            params.gear_idx = target_gear;
        }
        mixer.set_params(params);
    }

    // 2. Bounded command drain + zero-alloc transfer of retired clips back to main-thread sink.
    if let Ok(mut inner) = mailbox.inner.try_lock() {
        if inner.current_generation != applied_gen {
            let reset_gear = inner.reset_gear_idx;
            if let Some((mut fresh, _)) = shared_params.try_load_with_gen() {
                fresh.gear_idx = reset_gear;
                mixer.set_params(fresh);
            }
            mixer.reset_stage_state_with_gear(reset_gear);
            applied_gen = inner.current_generation;
            mailbox
                .applied_reset_generation
                .store(applied_gen, Ordering::Release);
        }
        mixer.drain_retired_into(&mut inner.retired);
        let mut consumed = 0usize;
        while consumed < MAX_COMMANDS_PER_BLOCK {
            let Some(&(cmd_gen, ref cmd_ref)) = inner.queue.front() else {
                break;
            };
            let is_ui = cmd_ref.is_ui();
            let owns_clip = cmd_ref.owns_clip();

            // Discard any stale pre-reset Stage/CoDriver command without dropping on RT thread.
            if !is_ui && cmd_gen != applied_gen {
                if owns_clip && inner.retired.len() >= inner.retired.capacity() {
                    break;
                }
                if let Some((_, stale)) = inner.queue.pop_front()
                    && let Some(clip) = stale.into_clip()
                {
                    inner.retired.push(clip);
                }
                consumed += 1;
                continue;
            }

            // Never admit a clip-owning command unless MixerState has guaranteed retirement space
            // for every currently-live clip plus this one (proves 0 frees during mix/reset).
            if owns_clip && !mixer.has_retirement_headroom() {
                break;
            }

            let Some((_, cmd)) = inner.queue.pop_front() else {
                break;
            };
            consumed += 1;
            match cmd {
                AudioCommand::PlayOneShot {
                    clip,
                    gain,
                    pitch,
                    pan,
                    bus,
                    exterior_origin,
                    distance_bus,
                    svf_cutoff_hz,
                } => {
                    if let Err(returned) = mixer.try_play_one_shot_filtered(
                        clip,
                        gain,
                        pitch,
                        pan,
                        bus,
                        exterior_origin,
                        distance_bus,
                        svf_cutoff_hz,
                    ) && inner.retired.len() < inner.retired.capacity()
                    {
                        inner.retired.push(returned);
                    }
                }
                AudioCommand::EnqueueCodriverClip(clip) => {
                    if let Err(returned) = mixer.try_enqueue_codriver_clip(clip)
                        && inner.retired.len() < inner.retired.capacity()
                    {
                        inner.retired.push(returned);
                    }
                }
                AudioCommand::EnqueueSpeechClip {
                    clip,
                    priority,
                    gain,
                    purge_queue,
                } => {
                    if let Err(returned) =
                        mixer.try_enqueue_speech_clip_with_purge(clip, priority, gain, purge_queue)
                        && inner.retired.len() < inner.retired.capacity()
                    {
                        inner.retired.push(returned);
                    }
                }
                AudioCommand::PlayImpactReaction { clip, gain } => {
                    if let Err(returned) = mixer.try_play_impact_reaction(clip, gain)
                        && inner.retired.len() < inner.retired.capacity()
                    {
                        inner.retired.push(returned);
                    }
                }
                AudioCommand::ClearCodriverQueue => {
                    mixer.clear_codriver_queue();
                    mixer.drain_retired_into(&mut inner.retired);
                }
                AudioCommand::EnqueueCodriverPreviewClip(clip) => {
                    if let Err(returned) = mixer.try_enqueue_codriver_preview_clip(clip)
                        && inner.retired.len() < inner.retired.capacity()
                    {
                        inner.retired.push(returned);
                    }
                }
                AudioCommand::ClearCodriverPreviewQueue => {
                    mixer.clear_codriver_preview_queue();
                    mixer.drain_retired_into(&mut inner.retired);
                }
                AudioCommand::TriggerFmodBackfire {
                    interior,
                    intensity,
                    throttle,
                    draw,
                } => {
                    let p = mixer.params;
                    if let Some(fmod) = mixer.engine.fmod_synth_mut() {
                        fmod.sync_listener_from_params(&p);
                        fmod.trigger_backfire(interior, intensity, throttle, draw);
                    }
                }
                AudioCommand::TriggerFmodBlowoff {
                    interior,
                    intensity,
                    draw,
                } => {
                    let p = mixer.params;
                    if let Some(fmod) = mixer.engine.fmod_synth_mut() {
                        fmod.sync_listener_from_params(&p);
                        fmod.trigger_blowoff(interior, intensity, draw);
                    }
                }
                AudioCommand::TriggerExhaustPopSequence { seed } => {
                    mixer.trigger_exhaust_pop_sequence(seed);
                }
            }
        }
        mixer.drain_retired_into(&mut inner.retired);
    }
}

/// Preloaded discrete one-shot sound effects.
struct SoundEffectBank {
    countdown: [Option<Arc<AudioClip>>; 4],
    /// Pre-synthesized fallback countdown chimes kept alive on main thread (zero RT Arc drops).
    countdown_fallback: [Arc<AudioClip>; 4],
    dogring: Vec<Arc<AudioClip>>,
    gear_changes: Vec<Arc<AudioClip>>,
    bov: Vec<Arc<AudioClip>>,
    bangs: Vec<Arc<AudioClip>>,
    /// Retail `[CAR::EXHAUST]` (`Audio/Cars/Effects/pop1..11.wav`, `RBR!0x004b16c0` -> `0x004af280`).
    exhaust_pops: Vec<Arc<AudioClip>>,
    /// Retail `[CAR::SQUEEKS]` (`Audio/Cars/Effects/SuspSqee/01..18.wav`, `RBR!0x004ac2c0` -> `0x004d7700`).
    squeeks: Vec<Arc<AudioClip>>,
    /// Retail `[CAR::EFFECTS]` `Effect1` (`Audio/Cars/Effects/Fire.wav`, `RBR!0x004ad1c0`, `1..20 m`).
    engine_fire: Option<Arc<AudioClip>>,
    suspension_hits: Vec<Arc<AudioClip>>,
    /// Graded 20-step `[IMPACT::RANGED]` pool (`01..20`, `RBR!0x004b2ed0`).
    impacts_ranged: Vec<Arc<AudioClip>>,
    impacts_hard: Vec<Arc<AudioClip>>,
    impacts_wood: Vec<Arc<AudioClip>>,
    impacts_panel: Vec<Arc<AudioClip>>,
    impacts_soft: Vec<Arc<AudioClip>>,
    /// Retail `[IMPACT::GLASS]` windscreen crack pool (`RBR!0x004b2d10`, `10..30 m`).
    impacts_glass: Vec<Arc<AudioClip>>,
    /// Retail `[IMPACT::SHATTER]` glass shatter pool (`RBR!0x004b2df0`, `10..50 m`).
    impacts_shatter: Vec<Arc<AudioClip>>,
    /// `[IMPACT::VARIOUS]` (`Audio/Impact/Glass/birdhit.wav`, `RBR!0x004b2460` / `0x005f7670`).
    impacts_birdstrike: Vec<Arc<AudioClip>>,
    /// Localized `Audio/Speech/Broken/<Loc>/*.ogg` (`DamageSpeechKind::ALL` order).
    damage_speech: [Option<Arc<AudioClip>>; 8],
    /// Localized `Audio/RallyIncident/<Loc>/snd_chopper.wav`.
    incident_chopper: Option<Arc<AudioClip>>,
    /// `Audio/Incident/sendheli.ogg`.
    incident_sendheli: Option<Arc<AudioClip>>,
    /// `Audio/Incident/w_way1.ogg`, `w_way2.ogg`.
    incident_wrong_way: Vec<Arc<AudioClip>>,
    /// `[IMPACT::SPEECH]` (`ugh.wav`, `ughhard.wav`).
    impact_speech: Vec<Arc<AudioClip>>,
    /// Trackside spectator siren (`Audio/Ambient/siren.wav`, `RBR!0x004d5d00`).
    siren: Option<Arc<AudioClip>>,
    wiper_up: Option<Arc<AudioClip>>,
    wiper_down: Option<Arc<AudioClip>>,
    wiper_eng: Option<Arc<AudioClip>>,
    ui_cursor_up: Option<Arc<AudioClip>>,
    ui_cursor_down: Option<Arc<AudioClip>>,
    ui_confirm: Option<Arc<AudioClip>>,
    ui_back: Option<Arc<AudioClip>>,
    ui_error: Option<Arc<AudioClip>>,
    /// Retail `CMenuSounds::PlaySfx` case 9 (`RBR!0x004ba690`): `[SFX::INGAME] GO` (`Audio/Game/Go.wav`)
    /// played on `g_codriver` (`0x01660e0c`) when adjusting `CODRV_VOL`.
    codriver_preview_go: Option<Arc<AudioClip>>,
    /// Retail `CMenuSounds::PlaySfx` case 9 Polish branch (`0x004ba730`): `[SFX::INGAME] POLISHGO`,
    /// falling back safely to `codriver_preview_go` when absent (matching NGP's 5 NULL guards).
    codriver_preview_polish_go: Option<Arc<AudioClip>>,
}

/// Retail Rally School intro briefing `Audio/RS/<Lang>/<id>.ogg` LUT (`rbr_sse_non4gb:0x004b8160`,
/// indices `0..=16` = `B1..B6, A1..A6, A8..A12`).
///
/// Provenance: rbr_sse_non4gb:0x004b8160, rbr_sse_non4gb:0x004b8200
pub const SCHOOL_INTRO_VOICEOVER_CLIPS: [u32; 17] = [
    294, 304, 320, 329, 342, 352, 373, 377, 385, 395, 400, 409, 410, 414, 415, 417, 420,
];

/// Retail Rally School post-run Fail (`SCOM_FAIL1..4`, `kind = 4`) voiceover LUT (`0x004b8200`).
pub const SCHOOL_FAIL_VOICEOVER_CLIPS: [u32; 4] = [499, 242, 236, 500];

/// Retail Rally School post-run Pass/OK (`SCOM_OK1..4`, `kind = 5`) voiceover LUT (`0x004b8200`).
pub const SCHOOL_PASS_VOICEOVER_CLIPS: [u32; 4] = [468, 235, 495, 496];

/// Retail Rally School post-run Perfect/Gold (`SCOM_PERF1..4`, `kind = 6`) voiceover LUT (`0x004b8200`).
pub const SCHOOL_PERFECT_VOICEOVER_CLIPS: [u32; 4] = [317, 467, 497, 498];

/// Resolves the retail `Audio/RS/<Lang>/<id>.ogg` clip ID for a post-run Rally School grade
/// (`0` = Fail, `1..=3` = Pass/OK, `4` = Perfect/Gold) and comment variant `0..=3` (`rand() & 3`,
/// synchronized with `SCOM_{FAIL,OK,PERF}1..4` in `0x00542aa0`/`0x005a2510`/`0x005a26a0`).
///
/// Provenance: rbr_sse_non4gb:0x004b8200, rbr_sse_non4gb:0x00542aa0, rbr_sse_non4gb:0x005a2510, rbr_sse_non4gb:0x005a26a0
#[must_use]
pub const fn school_post_run_voiceover_clip_id(grade_0_4: u8, variant_0_3: u8) -> u32 {
    let idx = (variant_0_3 & 3) as usize;
    match grade_0_4 {
        0 => SCHOOL_FAIL_VOICEOVER_CLIPS[idx],
        1..=3 => SCHOOL_PASS_VOICEOVER_CLIPS[idx],
        _ => SCHOOL_PERFECT_VOICEOVER_CLIPS[idx],
    }
}

/// Maps `audio.dat` `"Audio/RS/<Lang>/<id>.ogg"` entries into a lightweight `(lang, id) -> (offset, size)`
/// table so Rally School instructor voiceovers stream lazily off-thread without retaining 88 MB.
fn index_school_voiceover_entries(dat_archive: Option<&DatArchive>) -> HashMap<(&'static str, u32), (usize, usize)> {
    const LANGS: [&str; 7] = ["Eng", "Fre", "Ger", "Spa", "Ita", "Czh", "Pol"];
    let Some(archive) = dat_archive else {
        return HashMap::new();
    };
    let mut index = HashMap::new();
    for entry in &archive.entries {
        if entry.is_dir || entry.size == 0 {
            continue;
        }
        let low = entry.full_path.to_ascii_lowercase();
        let Some(pos) = low.find("/audio/rs/") else {
            continue;
        };
        let rest = &low[pos + "/audio/rs/".len()..];
        let Some((lang_raw, file_raw)) = rest.split_once('/') else {
            continue;
        };
        let Some(stem) = file_raw.strip_suffix(".ogg") else {
            continue;
        };
        let Ok(clip_id) = stem.parse::<u32>() else {
            continue;
        };
        if let Some(&lang_canon) = LANGS.iter().find(|&&l| l.eq_ignore_ascii_case(lang_raw)) {
            index.insert((lang_canon, clip_id), (entry.abs_offset, entry.size));
        }
    }
    index
}

/// Top-level native audio engine owned by `rbr-viewer` or headless test harnesses.
pub struct AudioEngine {
    pub sample_rate: u32,
    pub engine_bank_label: String,
    pub fmod_bank: Option<FmodBankSummary>,
    pub output_active: bool,
    pub replay_music_track: Option<String>,
    _stream: Option<AudioOutputStream>,
    headless_mixer: Option<Arc<Mutex<MixerState>>>,
    shared_params: Arc<AtomicVehicleParams>,
    mailbox: Arc<AudioMailbox>,
    sfx: SoundEffectBank,
    fmod_oneshots: Option<FmodOneShotBank>,
    audio_ini: AudioIniConfig,
    sound_music_cfg: SoundMusicConfig,
    replay_track_paths: Vec<String>,
    /// Extracted Warthog `"INFO"` / Vorbis metadata parallel to `replay_track_paths` (`RBR!0x004dc2b0`).
    replay_track_metadata: Vec<OggTrackMetadata>,
    replay_stage_slot: u32,
    replay_seed: u32,
    prev_replay_track: Option<String>,
    active_replay_track_idx: u16,
    replay_track_generation: u64,
    last_interior_view: bool,
    last_in_replay: bool,
    last_throttle: f32,
    prev_water_depth: f32,
    prev_broken_props: u32,
    prev_windshield_damage: f32,
    prev_engine_fire: bool,
    prev_heavy_shatter_impulse: bool,
    rain_intensity: f32,
    wind_ambient: f32,
    crowd_level: f32,
    wall_reflection_l: f32,
    wall_reflection_r: f32,
    refl_dist_l_m: f32,
    refl_dist_r_m: f32,
    has_dls_refl_distances: bool,
    doppler_ratio: f32,
    tv_cam_active: bool,
    heli_level: f32,
    heli_use_cockpit_clip: bool,
    dc_ambient_slot: u8,
    service_ambience_level: f32,
    gear_grind_volume: f32,
    crunch_pulse_frames: u8,
    crunch_pulse_amp: f32,
    tarmac_skid_threshold: f32,
    loose_skid_threshold: f32,
    engine_min_rpm: f32,
    engine_cam_scale: f32,
    is_rally_school: bool,
    stage_elapsed_s: f32,
    speech_locale: &'static str,
    music_mode: MusicMode,
    vehicle_paused: bool,
    codriver_cache: HashMap<PathBuf, Arc<AudioClip>>,
    /// Lightweight `audio.dat` byte-range index for `Audio/RS/<Lang>/<id>.ogg` (`0x004b80c0`).
    school_dat_index: HashMap<(&'static str, u32), (usize, usize)>,
    /// Off-thread decoded Rally School instructor voiceover cache keyed by `(speech_locale, clip_id)`.
    school_voice_cache: HashMap<(&'static str, u32), Arc<AudioClip>>,
    rng_counter: usize,
    muted: bool,
}

impl AudioEngine {
    /// Initializes the real-time audio engine (pass `headless = true` for offline tests/CI).
    #[must_use]
    pub fn new(game_root: &Path, car_name: &str, headless: bool) -> Self {
        Self::new_with_options(game_root, None, car_name, headless, 0)
    }

    /// Initializes the real-time audio engine with explicit optional `car_slot` for
    /// `AudioFMOD/AudioFMOD.ini` `[CarXX]` `bankName` & `masterVolume` overrides.
    #[must_use]
    pub fn new_for_slot(
        game_root: &Path,
        car_slot: Option<usize>,
        car_name: &str,
        headless: bool,
    ) -> Self {
        Self::new_with_options(game_root, car_slot, car_name, headless, 0)
    }

    /// Initializes the audio engine with explicit `car_slot` and deterministic `music_seed`
    /// for `[MUSICPC::REPLAY]` track selection (`RBR!0x004b4760`).
    #[must_use]
    pub fn new_with_options(
        game_root: &Path,
        car_slot: Option<usize>,
        car_name: &str,
        headless: bool,
        music_seed: u32,
    ) -> Self {
        Self::new_with_stage_options(game_root, car_slot, car_name, headless, music_seed, music_seed)
    }

    /// Initializes the audio engine with explicit `car_slot`, `replay_stage_slot`, and `music_seed`
    /// so `[MUSICPC::REPLAY]` selection honors both non-random stage selectors and random mode
    /// (`RBR!0x004b4760`) on every Replay mode entry.
    #[must_use]
    pub fn new_with_stage_options(
        game_root: &Path,
        car_slot: Option<usize>,
        car_name: &str,
        headless: bool,
        replay_stage_slot: u32,
        music_seed: u32,
    ) -> Self {
        let (mut engine, fmod_oneshots) =
            EngineSynth::load_for_car_with_slot(game_root, car_slot, car_name);
        let engine_bank_label = engine.bank_label.clone();
        let fmod_bank = engine.fmod_bank.clone();

        let normal_clips = [
            load_clip_opt(&game_root.join("Audio/Surfaces/Normal/normtarmac.wav")),
            load_clip_opt(&game_root.join("Audio/Surfaces/Normal/normgravel.wav")),
            load_clip_opt(&game_root.join("Audio/Surfaces/Normal/normsnow.wav")),
        ];
        let skid_clips = [
            load_clip_opt(&game_root.join("Audio/Surfaces/Skid/skidtarmac.wav")),
            load_clip_opt(&game_root.join("Audio/Surfaces/Skid/skidgravel.wav")),
            load_clip_opt(&game_root.join("Audio/Surfaces/Skid/skidsnow.wav")),
        ];

        // Parse `audio.dat` once for spatial impact, gravel ping, scrape, wiper, wind, crowd & music pools.
        let dat_bytes = std::fs::read(resolve_existing_ci(&game_root.join("audio.dat"))).ok();
        let dat_archive = dat_bytes.as_deref().and_then(|b| DatArchive::parse(b).ok());
        let dat_ctx = dat_bytes
            .as_deref()
            .zip(dat_archive.as_ref());

        let audio_ini_opt = AudioIniConfig::load_from_game_root(game_root);
        let audio_ini = audio_ini_opt.clone().unwrap_or_default();
        let ingame_defs_opt = load_ini_loose_or_dat(
            game_root,
            dat_ctx,
            "Audio/Ingame.ini",
            "audio/ingame.ini",
        )
        .map(|d| IngameSoundDefs::from_ini(&d));
        if let Some(cars_ini_doc) =
            load_ini_loose_or_dat(game_root, dat_ctx, "Audio/Cars/Cars.ini", "cars/cars.ini")
        {
            let cars_ini = CarsAudioIni::from_ini(&cars_ini_doc);
            engine.set_low_shelf_freq_hz(cars_ini.low_shelf_freq_for_slot(car_slot));
        }

        let (ambient_clips, sound_music_cfg, replay_track_paths, replay_track_metadata) =
            load_ambient_clips(game_root, dat_ctx, car_slot);
        let mut mixer = MixerState::new(48_000.0, engine, normal_clips, skid_clips)
            .with_fmod_oneshots(fmod_oneshots.clone())
            .with_ambient_clips(ambient_clips)
            .with_dc_ambient_clips(load_dc_ambient_clips(game_root));
        if let Some(cfg) = &audio_ini_opt {
            mixer = mixer.with_audio_ini(cfg, car_slot);
        }
        if let Some(defs) = &ingame_defs_opt {
            mixer = mixer.with_ingame_sound_defs(defs);
        }

        let (tarmac_skid_threshold, loose_skid_threshold) =
            rbr_formats::ini::load_ngp_skid_sound_thresholds(game_root);
        let init_params = AudioVehicleParams {
            tarmac_skid_threshold,
            loose_skid_threshold,
            ..AudioVehicleParams::default()
        };
        let shared_params = Arc::new(AtomicVehicleParams::new(init_params));
        let mailbox = Arc::new(AudioMailbox::new());

        let (stream, headless_mixer, sample_rate, device_active) = if headless {
            let m = Arc::new(Mutex::new(mixer));
            // Pre-initialize lazy Mutex OnceBox off the RT thread.
            drop(m.lock());
            (None, Some(m), 48_000u32, false)
        } else {
            match open_output_stream(mixer, Arc::clone(&shared_params), Arc::clone(&mailbox)) {
                Ok((s, sr)) => (Some(s), None, sr, true),
                Err((err, fallback_mixer)) => {
                    eprintln!("rbr-audio: audio device unavailable ({err}), running silent/offline");
                    let sr = fallback_mixer.sample_rate.round() as u32;
                    let m = Arc::new(Mutex::new(*fallback_mixer));
                    drop(m.lock());
                    (None, Some(m), sr.max(8_000), false)
                }
            }
        };

        let speech_locale = "Eng";
        let sfx = load_sound_effect_bank(game_root, dat_ctx, sample_rate, speech_locale);
        let school_dat_index = index_school_voiceover_entries(dat_archive.as_ref());

        Self {
            sample_rate,
            engine_bank_label,
            fmod_bank,
            output_active: device_active,
            replay_music_track: None,
            _stream: stream,
            headless_mixer,
            shared_params,
            mailbox,
            sfx,
            fmod_oneshots,
            audio_ini,
            sound_music_cfg,
            replay_track_paths,
            replay_track_metadata,
            replay_stage_slot,
            replay_seed: music_seed,
            prev_replay_track: None,
            active_replay_track_idx: 0,
            replay_track_generation: 0,
            last_interior_view: false,
            last_in_replay: false,
            last_throttle: 0.0,
            prev_water_depth: 0.0,
            prev_broken_props: 0,
            prev_windshield_damage: 0.0,
            prev_engine_fire: false,
            prev_heavy_shatter_impulse: false,
            rain_intensity: 0.0,
            wind_ambient: 0.15,
            crowd_level: 0.0,
            wall_reflection_l: 0.0,
            wall_reflection_r: 0.0,
            refl_dist_l_m: 5.78,
            refl_dist_r_m: 7.82,
            has_dls_refl_distances: false,
            doppler_ratio: 1.0,
            tv_cam_active: false,
            heli_level: 0.0,
            heli_use_cockpit_clip: false,
            dc_ambient_slot: 0,
            service_ambience_level: 0.0,
            gear_grind_volume: 0.85,
            crunch_pulse_frames: 0,
            crunch_pulse_amp: 0.0,
            tarmac_skid_threshold,
            loose_skid_threshold,
            engine_min_rpm: 500.0,
            engine_cam_scale: 0.0,
            is_rally_school: false,
            stage_elapsed_s: 0.0,
            speech_locale,
            music_mode: MusicMode::Off,
            vehicle_paused: false,
            codriver_cache: HashMap::new(),
            school_dat_index,
            school_voice_cache: HashMap::new(),
            rng_counter: 0,
            muted: false,
        }
    }

    #[must_use]
    pub fn audio_ini(&self) -> &AudioIniConfig {
        &self.audio_ini
    }

    /// Configures NGP's per-car engine stall/idle audio mute floor (`NGP!0x1004b371` writing
    /// `DAT_10185adc = 0.75 * idle_rpm`, patched into `RBR!0x004b0860` & `0x004b08de`).
    /// Passing `<= 0.0` or non-finite resets cleanly to vanilla's `500.0 RPM` floor and syncs
    /// immediately to the RT audio thread's lock-free shared params.
    pub fn set_engine_idle_rpm(&mut self, idle_rpm: f32) {
        self.engine_min_rpm = if idle_rpm.is_finite() && idle_rpm > 0.0 {
            (idle_rpm * 0.75).clamp(150.0, 2000.0)
        } else {
            500.0
        };
        self.shared_params.set_engine_min_rpm(self.engine_min_rpm);
    }

    /// Returns the active engine audio mute floor in RPM (`500.0` vanilla, `0.75 * idle_rpm` NGP).
    #[must_use]
    pub const fn engine_min_rpm(&self) -> f32 {
        self.engine_min_rpm
    }

    /// Sets retail legacy `.eng` / `CDXTurbo` / wall-reflection camera loudness scale
    /// (`RBR!0x004b0e42..0x004b0ebe -> 0x004ac8c0` `[esi+0x1d8]`, `A3a-O5-1`:
    /// `1.0` modes `0..=8`, `0.8` modes `>= 9` & external cinematics).
    pub fn set_engine_cam_scale(&mut self, scale: f32) {
        self.engine_cam_scale = sanitize_f32(scale, 0.0).clamp(0.0, 2.0);
        self.shared_params
            .set_engine_cam_scale(self.engine_cam_scale);
    }

    /// Returns the loaded `[NGP]` `(tarmacSkidSoundThreshold, skidSoundThreshold)` thresholds.
    #[must_use]
    pub const fn skid_sound_thresholds(&self) -> (f32, f32) {
        (self.tarmac_skid_threshold, self.loose_skid_threshold)
    }

    #[must_use]
    pub fn speech_locale(&self) -> &'static str {
        self.speech_locale
    }

    /// Diagnostic summary of loaded retail speech/incident/ambient SFX pools:
    /// `(damage_clip_count, has_chopper, has_sendheli, wrong_way_count, impact_speech_count, has_siren, bov_count, hard_impacts, panel_impacts, soft_impacts, bangs_count)`.
    #[must_use]
    pub fn loaded_sfx_counts(&self) -> (usize, bool, bool, usize, usize, bool, usize, usize, usize, usize, usize) {
        (
            self.sfx.damage_speech.iter().filter(|c| c.is_some()).count(),
            self.sfx.incident_chopper.is_some(),
            self.sfx.incident_sendheli.is_some(),
            self.sfx.incident_wrong_way.len(),
            self.sfx.impact_speech.len(),
            self.sfx.siren.is_some(),
            self.sfx.bov.len(),
            self.sfx.impacts_hard.len(),
            self.sfx.impacts_panel.len(),
            self.sfx.impacts_soft.len(),
            self.sfx.bangs.len(),
        )
    }

    /// Diagnostic summary of Bundle 3 car & glass SFX pools:
    /// `(exhaust_pops, squeeks, impacts_glass, impacts_shatter, has_engine_fire)`.
    #[must_use]
    pub fn loaded_bundle3_sfx_counts(&self) -> (usize, usize, usize, usize, bool) {
        (
            self.sfx.exhaust_pops.len(),
            self.sfx.squeeks.len(),
            self.sfx.impacts_glass.len(),
            self.sfx.impacts_shatter.len(),
            self.sfx.engine_fire.is_some(),
        )
    }

    /// Returns the extracted Warthog `"INFO"` / Vorbis metadata for the currently selected Replay
    /// music track (`RBR!0x004dc2b0` -> `0x004b4bf0`), or `None` outside Replay / when unavailable.
    #[must_use]
    pub fn active_replay_track_metadata(&self) -> Option<&OggTrackMetadata> {
        if self.music_mode != MusicMode::Replay {
            return None;
        }
        self.replay_track_metadata
            .get(usize::from(self.active_replay_track_idx))
    }

    /// Monotonic generation incremented each time Replay mode selects a track (`RBR!0x004b4760`),
    /// allowing `rbr-viewer` to trigger the 10-second `CMusic` track overlay banner (`0x004b4490`).
    #[must_use]
    pub const fn replay_track_generation(&self) -> u64 {
        self.replay_track_generation
    }

    /// Updates continuous mechanical-damage RT parameters (`cooler.wav`, broken driveshaft clicks,
    /// damaged gearbox dogring rattle) lock-free.
    pub fn set_car_audio_extras(&self, extras: CarAudioExtras) {
        self.shared_params.set_car_extras(extras);
    }

    /// Starts the retail 11-event `[CAR%d::EXHAUSTNEW]` pop sequencer (`RBR!0x004b0940` -> `0x004af180`).
    pub fn trigger_exhaust_pop_sequence(&self, seed: u8) {
        if self.muted {
            return;
        }
        self.mailbox
            .push_bounded(AudioCommand::TriggerExhaustPopSequence { seed: seed & 3 });
    }

    /// Retail `OSND_INCAR` (`RBR!0x004b0de9..0x004b0e0c`, `A3a-O2-1`): forces `[CSound+0x106ec]`
    /// (`bInsideCar = 1`) whenever `force_in_car_sound` is enabled and NOT in Replay mode.
    #[inline]
    fn effective_interior_view(&self, raw_interior_view: bool) -> bool {
        raw_interior_view
            || (!self.last_in_replay
                && self.music_mode != MusicMode::Replay
                && self.shared_params.force_in_car_sound.load(Ordering::Relaxed))
    }

    /// Triggers a retail windscreen glass crack sound (`[IMPACT::GLASS]`, `RBR!0x004b2d10`, `10..30 m`).
    pub fn trigger_glass_crack(&mut self, pan: f32) -> bool {
        if self.muted || self.sfx.impacts_glass.is_empty() {
            return false;
        }
        let idx = self.next_idx(self.sfx.impacts_glass.len());
        let clip = Arc::clone(&self.sfx.impacts_glass[idx]);
        let gain = (0.78 * self.audio_ini.amp.impacts).clamp(0.0, 1.0);
        if gain > 1e-4 {
            // `A3a-O2-3`: `CCollisionSnd` (`0x004b2d10`) does not call `0x4d4870` (`1000 Hz` LP).
            self.play_stage_one_shot_bus(
                clip,
                gain,
                1.0,
                sanitize_f32(pan, 0.0).clamp(-1.0, 1.0),
                false,
                DistanceBus::ImpactGlass,
            );
            return true;
        }
        false
    }

    /// Triggers a retail glass shatter sound (`[IMPACT::SHATTER]`, `RBR!0x004b2df0`, `10..50 m`).
    pub fn trigger_glass_shatter(&mut self, pan: f32) -> bool {
        if self.muted || self.sfx.impacts_shatter.is_empty() {
            return false;
        }
        let idx = self.next_idx(self.sfx.impacts_shatter.len());
        let clip = Arc::clone(&self.sfx.impacts_shatter[idx]);
        let gain = (0.86 * self.audio_ini.amp.impacts).clamp(0.0, 1.0);
        if gain > 1e-4 {
            // `A3a-O2-3`: `CCollisionSnd` (`0x004b2df0`) does not call `0x4d4870` (`1000 Hz` LP).
            self.play_stage_one_shot_bus(
                clip,
                gain,
                1.0,
                sanitize_f32(pan, 0.0).clamp(-1.0, 1.0),
                false,
                DistanceBus::ImpactShatter,
            );
            return true;
        }
        false
    }

    /// Triggers retail's one-shot engine bay fire ignition sound (`Audio/Cars/Effects/Fire.wav`,
    /// `RBR!0x004ad1c0` + NGP `0x004ad28a`, `1..20 m`, `AMP::Enginefire`).
    pub fn trigger_engine_fire(&self) -> bool {
        if self.muted {
            return false;
        }
        if let Some(clip) = &self.sfx.engine_fire {
            let gain = self.audio_ini.amp.engine_fire.clamp(0.0, 1.5);
            if gain > 1e-4 {
                // `A3a-O2-3`: `EngineFire` (`0x004ad1c0`) does not call `0x4d4870` (`1000 Hz` LP).
                self.play_stage_one_shot_bus(
                    Arc::clone(clip),
                    gain,
                    1.0,
                    0.0,
                    false,
                    DistanceBus::EngineFire,
                );
                return true;
            }
        }
        false
    }

    /// Triggers an interior-only chassis/suspension squeak (`[CAR::SQUEEKS]`, `RBR!0x004d7700`),
    /// strictly at retail half-speed pitch `0.5` (`0x3f000000`) through the `1000 Hz` interior LP.
    pub fn trigger_suspension_squeek(&mut self, pan: f32) -> bool {
        let eff_interior = self.effective_interior_view(self.last_interior_view);
        if self.muted || !eff_interior || self.sfx.squeeks.is_empty() {
            return false;
        }
        let idx = self.next_idx(self.sfx.squeeks.len());
        let clip = Arc::clone(&self.sfx.squeeks[idx]);
        let gain = (0.65 * self.audio_ini.amp.squeeks).clamp(0.0, 1.5);
        if gain > 1e-4 {
            // Exact `RBR!0x004d7735..0x004d7748` (`A3a-O1-3`): `Squeeks` multiplies `[0x1660e10]`
            // (`EFF_VOL` via non-`DistanceBus::Tire` Stage voice), NOT `TIRE_VOL` (`[0x1660e18]`),
            // and applies no `[SOUNDDEF::*]` min/max distance override (`DistanceBus::None`).
            self.play_exterior_one_shot_panned_bus(
                clip,
                gain,
                0.5,
                sanitize_f32(pan, 0.0).clamp(-1.0, 1.0),
                DistanceBus::None,
            );
            return true;
        }
        false
    }

    /// Reloads localized `Audio/Speech/Broken/<Loc>/*.ogg`, `Audio/RallyIncident/<Loc>/snd_chopper.wav`,
    /// and sets the active `Audio/RS/<Loc>/` Rally School voiceover directory from `LocaleCode`
    /// (`rbr_sse_non4gb:0x004b8030`: `Cze -> Czh`, `Pol -> Pol`, `Rus -> Eng`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004b8030
    pub fn set_speech_locale_code(&mut self, game_root: &Path, locale: LocaleCode) {
        let loc = locale.speech_rs_dir();
        if loc == self.speech_locale {
            return;
        }
        let dat_bytes = std::fs::read(resolve_existing_ci(&game_root.join("audio.dat"))).ok();
        let dat_archive = dat_bytes.as_deref().and_then(|b| DatArchive::parse(b).ok());
        let dat_ctx = dat_bytes.as_deref().zip(dat_archive.as_ref());
        let (damage_speech, incident_chopper) = load_localized_speech_clips(game_root, dat_ctx, loc);
        self.sfx.damage_speech = damage_speech;
        self.sfx.incident_chopper = incident_chopper;
        self.speech_locale = loc;
        self.school_voice_cache.clear();
    }

    /// Reloads localized `Audio/Speech/Broken/<Loc>/*.ogg` and `Audio/RallyIncident/<Loc>/snd_chopper.wav`
    /// off the RT thread when the user switches co-driver voice pack (`RBR!0x004b8030`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004b8030
    pub fn set_speech_locale_for_voice_pack(&mut self, game_root: &Path, voice_pack: Option<&str>) {
        let loc = locale_dir_for_voice_pack(voice_pack);
        if loc == self.speech_locale {
            return;
        }
        let dat_bytes = std::fs::read(resolve_existing_ci(&game_root.join("audio.dat"))).ok();
        let dat_archive = dat_bytes.as_deref().and_then(|b| DatArchive::parse(b).ok());
        let dat_ctx = dat_bytes.as_deref().zip(dat_archive.as_ref());
        let (damage_speech, incident_chopper) = load_localized_speech_clips(game_root, dat_ctx, loc);
        self.sfx.damage_speech = damage_speech;
        self.sfx.incident_chopper = incident_chopper;
        self.speech_locale = loc;
    }

    #[must_use]
    pub fn is_fmod_active(&self) -> bool {
        self.fmod_bank.is_some()
    }

    #[must_use]
    pub fn fmod_oneshots(&self) -> Option<&FmodOneShotBank> {
        self.fmod_oneshots.as_ref()
    }

    #[must_use]
    pub fn pending_command_count(&self) -> usize {
        self.mailbox.pending_len()
    }

    /// Reclaims any retired clips off the audio thread.
    pub fn reclaim_retired(&self) {
        self.mailbox.reclaim_off_thread();
        if let Some(m) = &self.headless_mixer
            && let Ok(mut guard) = m.lock()
        {
            guard.reclaim_retired();
        }
    }

    /// Updates live gear-grinding audio gain (`0.0..=1.0`, `[HSHIFTER] grind_volume`).
    pub fn set_gear_grind_volume(&mut self, volume: f32) {
        self.gear_grind_volume = sanitize_f32(volume, 0.85).clamp(0.0, 1.0);
    }

    /// Updates dynamic weather/stage environment intensities (`rain_intensity`, `wind_ambient`,
    /// `crowd_level` in `0.0..=1.0`).
    pub fn set_environment_audio(&mut self, rain: f32, wind: f32, crowd: f32) {
        self.rain_intensity = sanitize_f32(rain, 0.0).clamp(0.0, 1.0);
        self.wind_ambient = sanitize_f32(wind, 0.0).clamp(0.0, 1.0);
        self.crowd_level = sanitize_f32(crowd, 0.0).clamp(0.0, 1.0);
    }

    /// Updates stereo trackside wall/bank reflection intensities (`0.0..=1.0`) and TV camera
    /// Doppler pitch ratio (`0.78..=1.28`, `1.0` = neutral).
    pub fn set_spatial_acoustics(&mut self, refl_l: f32, refl_r: f32, doppler_ratio: f32) {
        self.wall_reflection_l = sanitize_f32(refl_l, 0.0).clamp(0.0, 1.0);
        self.wall_reflection_r = sanitize_f32(refl_r, 0.0).clamp(0.0, 1.0);
        self.refl_dist_l_m = 5.78;
        self.refl_dist_r_m = 7.82;
        self.has_dls_refl_distances = false;
        self.doppler_ratio = sanitize_f32(doppler_ratio, 1.0).clamp(0.70, 1.40);
    }

    /// Updates stereo `.dls` environmental reflections with explicit authored left/right path
    /// distances in meters (`prop_kind 21..=24`, `RBR!0x00477e46 -> 0x004acba4`) and Doppler ratio.
    pub fn set_spatial_acoustics_with_distances(
        &mut self,
        refl_l: f32,
        refl_r: f32,
        dist_l_m: f32,
        dist_r_m: f32,
        doppler_ratio: f32,
    ) {
        self.wall_reflection_l = sanitize_f32(refl_l, 0.0).clamp(0.0, 1.0);
        self.wall_reflection_r = sanitize_f32(refl_r, 0.0).clamp(0.0, 1.0);
        self.refl_dist_l_m = sanitize_f32(dist_l_m, 5.78).clamp(1.0, 190.0);
        self.refl_dist_r_m = sanitize_f32(dist_r_m, 7.82).clamp(1.0, 190.0);
        self.has_dls_refl_distances = true;
        self.doppler_ratio = sanitize_f32(doppler_ratio, 1.0).clamp(0.70, 1.40);
    }

    /// Updates Trackside TV camera ambience state (exterior birds gate + `.dls` Sec3 `flags & 0x2`
    /// helicopter rotor loop selection, `RBR!0x004ab1b0` / `0x004d5800`).
    pub fn set_tv_camera_audio(&mut self, tv_cam_active: bool, heli_level: f32, heli_cockpit: bool) {
        self.tv_cam_active = tv_cam_active;
        self.heli_level = sanitize_f32(heli_level, 0.0).clamp(0.0, 1.0);
        self.heli_use_cockpit_clip = heli_cockpit;
    }

    /// Sets whether the active session is Rally School (`RBR!0x00565470() == 7`, `A3a-O4-4`):
    /// the sole condition that skips Replay ambient proximity ducking (`RBR!0x004aaf8d`).
    pub fn set_is_rally_school(&mut self, is_school: bool) {
        self.is_rally_school = is_school;
        self.shared_params.set_is_rally_school(is_school);
    }

    /// Updates live stage elapsed clock `[CHUD+0x140]` in seconds (`RBR!0x004d2ea9`, `0x00573ea3`,
    /// `A3a-O7-5`) to switch `CDXSpeech` inter-clip gap between `0.37151927 s` (`<= 0.0`) and `0.0 s` (`> 0.0`).
    pub fn set_stage_elapsed_s(&mut self, elapsed_s: f32) {
        self.stage_elapsed_s = sanitize_f32(elapsed_s, 0.0).max(0.0);
        self.shared_params.set_stage_elapsed_s(self.stage_elapsed_s);
    }

    /// Sets the active `DirectorsCut.dll` looping ambient WAV (`0x10086b30` / `0x10086ec0`):
    /// `None` = stopped, `Some(0)` = `heli1.wav`, `Some(1)` = `heli2.wav`, `Some(2)` = `crowd1.wav`.
    pub fn set_dc_ambient_sound(&mut self, slot: Option<u8>) {
        self.dc_ambient_slot = slot.map_or(0, |s| s.min(2) + 1);
        self.shared_params
            .set_dc_ambient_slot(self.dc_ambient_slot);
    }

    /// Number of loaded `[IMPACT::RANGED]` severity-graded impact clips (`01..20`, `RBR!0x004b2ed0`).
    #[must_use]
    pub fn ranged_impact_count(&self) -> usize {
        self.sfx.impacts_ranged.len()
    }

    /// Exact retail `RBR!0x004b2ed0..0x004b2ff6` `[IMPACT::RANGED]` index selector:
    /// returns `None` below `power < 200.0` (`0x730890`), otherwise computes
    /// `idx = floor((power - 200.0) * 0.005) + (jitter % 3)`; if `idx >= len`, retail
    /// `0x004b2f2a..0x004b2f40` top-caps to `len - 1 - (jitter % 3)` (spanning the last 3 clips).
    ///
    /// Provenance: rbr_sse_non4gb:0x004b2ed0
    #[must_use]
    pub fn ranged_impact_index(power: f32, jitter: usize, len: usize) -> Option<usize> {
        if len == 0 || !power.is_finite() || power < 200.0 {
            return None;
        }
        let base = ((power - 200.0) * 0.005).max(0.0).floor() as usize;
        let j = jitter % 3;
        let idx = base + j;
        if idx < len {
            Some(idx)
        } else {
            Some(len.saturating_sub(1 + j))
        }
    }

    /// Triggers the retail trackside spectator airhorn/siren (`Audio/Ambient/siren.wav`,
    /// `RBR!0x004d5d00 -> 0x004d5bf0`, `RA2-1`): retail returns immediately when `[g_pSoundMgr+0x106ec]`
    /// (`bInsideCar`) is nonzero (`0x004d5bfc..0x004d5c0d`), otherwise sets `DS3DMODE_HEADRELATIVE` at
    /// `5..=20 m` from the trackside camera/listener (`MinDistance = 1 m`, `MaxDistance = 30 m`),
    /// NOT car-to-camera distance, scaled by `audio.ini[AMP::SOUNDS].Horn`.
    ///
    /// Provenance: rbr_sse_non4gb:0x004d5bf0
    pub fn trigger_spectator_siren(&mut self) {
        if self.muted || self.effective_interior_view(self.last_interior_view) {
            return;
        }
        if let Some(clip) = &self.sfx.siren {
            self.rng_counter = self.rng_counter.wrapping_add(1);
            let listener_dist_m = 5.0 + ((self.rng_counter & 15) as f32);
            // Normalized DirectSound3D `1..30 m` rolloff at listener-relative `5..=20 m`.
            let inv = 1.0 / listener_dist_m;
            let inv_max = 1.0 / 30.0;
            let listener_atten = ((inv - inv_max) / (1.0 - inv_max)).clamp(0.0, 1.0);
            let gain = (0.80 * self.audio_ini.amp.horn * listener_atten).clamp(0.0, 1.0);
            if gain > 1e-4 {
                // Retail `RBR!0x004d5bf0` never calls `0x004d4870` (`1000 Hz` interior LP),
                // so an active siren stays unfiltered across exterior->interior camera cuts (`A3a-O3-1`).
                self.play_stage_one_shot_bus(
                    Arc::clone(clip),
                    gain,
                    1.0,
                    0.0,
                    false,
                    DistanceBus::None,
                );
            }
        }
    }

    /// Updates the stage selector & seed used for `[MUSICPC::REPLAY]` selection (`RBR!0x004b4760`).
    pub fn set_replay_music_context(&mut self, stage_slot: u32, seed: u32) {
        self.replay_stage_slot = stage_slot;
        self.replay_seed = seed;
    }

    /// Selects active background music mode (`RBR!0x004b4760`: Frontend / Service Park / Replay / Off).
    /// Entering `MusicMode::Replay` from another mode runs `RBR!0x004b4760` replay selection
    /// skipping the previous replay track when another distinct track is available.
    pub fn set_music_mode(&mut self, mode: MusicMode) {
        self.mailbox.try_reclaim_off_thread();
        let entering_replay = mode == MusicMode::Replay && self.music_mode != MusicMode::Replay;
        if entering_replay {
            if self.replay_track_paths.is_empty() {
                self.replay_music_track = None;
            } else {
                let selected = self
                    .sound_music_cfg
                    .select_replay_track(
                        self.replay_stage_slot,
                        self.replay_seed,
                        self.prev_replay_track.as_deref(),
                    )
                    .and_then(|chosen| {
                        self.replay_track_paths
                            .iter()
                            .position(|p| p.eq_ignore_ascii_case(chosen))
                            .map(|idx| (idx, chosen.to_string()))
                    })
                    .or_else(|| {
                        self.replay_track_paths
                            .first()
                            .map(|p| (0usize, p.clone()))
                    });
                if let Some((idx, chosen)) = selected {
                    self.active_replay_track_idx = idx as u16;
                    self.shared_params.set_replay_track_idx(idx as u16);
                    self.prev_replay_track = Some(chosen.clone());
                    self.replay_music_track = Some(chosen);
                    self.replay_seed = self.replay_seed.wrapping_add(17);
                    self.replay_track_generation = self.replay_track_generation.wrapping_add(1);
                }
            }
        }
        self.music_mode = mode;
        self.shared_params.set_music_mode(mode);
        let svc_lvl = if mode == MusicMode::ServicePark { 1.0 } else { 0.0 };
        self.service_ambience_level = svc_lvl;
        self.shared_params.set_service_ambience_level(svc_lvl);
    }

    /// Computes full 360° listener-relative 3D azimuth in degrees (`[-180°, +180°]`: `0°`=ahead,
    /// `+90°`=right, `-90°`=left, `±180°`=behind; `fmodstudio.dll!0x1800fa314`, `A3a-O7-1`/`A3b-O7-2`)
    /// and unclipped `1.0x` lateral stereo pan (`[-1.0, 1.0]`, `RBR!0x004ce45c..0x004ce57f`).
    #[must_use]
    pub fn compute_3d_azimuth_and_pan(
        source_pos: [f32; 3],
        cam_eye: [f32; 3],
        cam_right: [f32; 3],
        cam_forward: [f32; 3],
    ) -> (f32, f32) {
        let dx = source_pos[0] - cam_eye[0];
        let dy = source_pos[1] - cam_eye[1];
        let dz = source_pos[2] - cam_eye[2];
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        if !dist.is_finite() || dist <= 1e-4 {
            return (0.0, 0.0);
        }
        let rel_x = dx * cam_right[0] + dy * cam_right[1] + dz * cam_right[2];
        let rel_fwd = dx * cam_forward[0] + dy * cam_forward[1] + dz * cam_forward[2];
        let az_deg = sanitize_f32(rel_x.atan2(rel_fwd).to_degrees(), 0.0).clamp(-180.0, 180.0);
        let pan = sanitize_f32(rel_x / dist, 0.0).clamp(-1.0, 1.0);
        (az_deg, pan)
    }

    /// Computes true 3D listener-relative `(wheel_pans, wheel_azimuths_deg)` for all 4 wheels
    /// `[FL, FR, RL, RR]` from actual physics wheel world positions (`NGP.dll!0x100b4290..0x100b4523`,
    /// `NgpFmodDaemon.exe!0x1400094b0`, `A3a-O7-1`/`A3b-O7-2`) in BOTH interior and exterior views.
    #[must_use]
    pub fn compute_wheel_3d_spatial(
        wheel_world_positions: [[f32; 3]; 4],
        cam_eye: [f32; 3],
        cam_right: [f32; 3],
        cam_forward: [f32; 3],
    ) -> ([f32; 4], [f32; 4]) {
        let mut pans = [0.0f32; 4];
        let mut azs = [0.0f32; 4];
        for i in 0..4 {
            let (az, pan) = Self::compute_3d_azimuth_and_pan(
                wheel_world_positions[i],
                cam_eye,
                cam_right,
                cam_forward,
            );
            pans[i] = pan;
            azs[i] = az;
        }
        (pans, azs)
    }

    /// Computes listener-relative 3D stereo pan in `[-1.0, 1.0]` for all four wheels
    /// `[FL, FR, RL, RR]` from car world pose and listener eye/right vectors (`0x1400094b0`,
    /// `RBR!0x004ce45c..0x004ce57f`, `A3a-O7-1`/`A3b-O7-2`: unclipped `1.0x` lateral projection,
    /// true geometry in both interior and exterior views).
    #[must_use]
    pub fn compute_wheel_pans(
        car_origin: [f32; 3],
        car_right: [f32; 3],
        car_forward: [f32; 3],
        cam_eye: [f32; 3],
        cam_right: [f32; 3],
        _interior: bool,
    ) -> [f32; 4] {
        const FALLBACK_PAN: [f32; 4] = [-0.55, 0.55, -0.55, 0.55];
        const WHEEL_OFFSETS: [(f32, f32); 4] = [
            (-0.80, 1.30),
            (0.80, 1.30),
            (-0.80, -1.30),
            (0.80, -1.30),
        ];
        std::array::from_fn(|i| {
            let (lat, lon) = WHEEL_OFFSETS[i];
            let wx = car_origin[0] + car_right[0] * lat + car_forward[0] * lon;
            let wy = car_origin[1] + car_right[1] * lat + car_forward[1] * lon;
            let wz = car_origin[2] + car_right[2] * lat + car_forward[2] * lon;
            let dx = wx - cam_eye[0];
            let dy = wy - cam_eye[1];
            let dz = wz - cam_eye[2];
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if dist > 1e-3 && dist.is_finite() {
                let raw_dot = (dx * cam_right[0] + dy * cam_right[1] + dz * cam_right[2]) / dist;
                sanitize_f32(raw_dot, FALLBACK_PAN[i]).clamp(-1.0, 1.0)
            } else {
                let side_dot = (car_right[0] * cam_right[0]
                    + car_right[1] * cam_right[1]
                    + car_right[2] * cam_right[2])
                    * lat.signum();
                sanitize_f32(side_dot, FALLBACK_PAN[i]).clamp(-1.0, 1.0)
            }
        })
    }

    /// Pauses or resumes continuous vehicle/stage audio while keeping UI SFX and menu music active.
    pub fn set_vehicle_paused(&mut self, paused: bool) {
        self.mailbox.try_reclaim_off_thread();
        self.vehicle_paused = paused;
        self.shared_params.set_vehicle_paused(paused);
    }

    /// Returns whether continuous vehicle/stage audio is currently paused.
    #[must_use]
    pub const fn vehicle_paused(&self) -> bool {
        self.vehicle_paused
    }

    /// Plays a crisp retail frontend UI navigation click (`Audio/Frontend/*.wav`) on the UI bus
    /// (unaffected by stage pause, stage restart, or co-driver ducking).
    pub fn play_ui_sfx(&self, kind: UiSfxKind) {
        let clip_opt = match kind {
            UiSfxKind::CursorUp => self.sfx.ui_cursor_up.as_ref(),
            UiSfxKind::CursorDown => self.sfx.ui_cursor_down.as_ref(),
            UiSfxKind::Confirm => self.sfx.ui_confirm.as_ref(),
            UiSfxKind::Back => self.sfx.ui_back.as_ref(),
            UiSfxKind::Error => self.sfx.ui_error.as_ref(),
        };
        if let Some(clip) = clip_opt {
            self.play_one_shot_on_bus(Arc::clone(clip), 0.52, 1.0, 0.0, VoiceBus::Ui);
        }
    }

    /// Plays retail `CMenuSounds::PlaySfx` case 9 (`RBR!0x004ba690` + 5 NGP NULL-guard patches):
    /// `[SFX::INGAME] POLISHGO` (when Polish and present) else `[SFX::INGAME] GO` (`Audio/Game/Go.wav`)
    /// on the lock-free `codriver_preview_queue` scaled by `g_codriver` (`0x01660e0c`, 0 RT allocs).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ba690, rbr_sse_non4gb:0x004ba5b0
    pub fn play_codriver_vol_preview(&self, is_polish: bool) {
        let clip = if is_polish {
            self.sfx
                .codriver_preview_polish_go
                .as_ref()
                .or(self.sfx.codriver_preview_go.as_ref())
        } else {
            self.sfx.codriver_preview_go.as_ref()
        }
        .unwrap_or(&self.sfx.countdown_fallback[0]);
        self.mailbox.clear_codriver_preview_queue();
        self.mailbox
            .push_bounded(AudioCommand::EnqueueCodriverPreviewClip(Arc::clone(clip)));
    }

    /// Triggers a retail suspension bottom-out/jounce thump (`Effects.ini` `[CAR::SUSPENSION]`,
    /// `RBR!0x004ae260` / `0x004d77c0`), gated on interior view (`0x004ae310`), panned to the
    /// active wheel, playing soft ranged impact (`(val + 1.0) * 200.0`) for `val > 0.01` and
    /// `[CAR::SUSPENSION]` at unity `pitch = 1.0` for `val > 0.80` (scaled by `amp.suspension`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ae260, rbr_sse_non4gb:0x004d77c0
    pub fn trigger_suspension_hit(&mut self, intensity: f32) {
        self.trigger_suspension_hit_wheel(0, intensity);
    }

    /// Per-wheel retail `CCarSound::OnSuspensionImpactSignal` (`RBR!0x004ae260` + `0x004d77c0`).
    pub fn trigger_suspension_hit_wheel(&mut self, wheel_idx: usize, intensity: f32) {
        if self.muted || !self.effective_interior_view(self.last_interior_view) {
            return;
        }
        let inten = sanitize_f32(intensity, 0.0).clamp(0.0, 1.0);
        if inten <= 0.01 {
            return;
        }
        let wi = wheel_idx.min(3);
        let pan = sanitize_f32(
            f32::from_bits(self.shared_params.wheel_pans[wi].load(Ordering::Relaxed)),
            if wi.is_multiple_of(2) { -0.55 } else { 0.55 },
        )
        .clamp(-1.0, 1.0);
        // Retail `0x004ae328..0x004ae330`: for `val > 0.01`, play ranged impact `(val + 1.0) * 200.0`.
        if !self.sfx.impacts_ranged.is_empty() {
            let jitter = self.next_idx(3);
            if let Some(r_idx) = Self::ranged_impact_index(
                (inten + 1.0) * 200.0,
                jitter,
                self.sfx.impacts_ranged.len(),
            ) {
                let clip = Arc::clone(&self.sfx.impacts_ranged[r_idx]);
                let ranged_gain = (0.12 + inten * 0.25) * self.audio_ini.amp.suspension;
                if ranged_gain > 1e-4 {
                    // `A3a-O2-3`: `CCollisionSnd::Ranged` (`0x004b2ed0`) does not call `0x4d4870` (`1000 Hz` LP).
                    self.play_stage_one_shot_bus(
                        clip,
                        ranged_gain,
                        1.0,
                        pan,
                        false,
                        DistanceBus::ImpactRanged,
                    );
                }
            }
        }
        // Retail `0x004ae367..0x004ae388` -> `0x004d77c0..0x004d7871` (`A3a-O7-9`): for `val > 0.80`,
        // pushes `1.0f` (`0x4ae381`), playing `[CAR::SUSPENSION]` at `1.0 * SFX_VOL * AMP::Suspension`
        // with unity `pitch = 1.0`.
        if inten > 0.80 && !self.sfx.suspension_hits.is_empty() {
            let gain = self.audio_ini.amp.suspension;
            if gain > 1e-4 {
                let idx = self.next_idx(self.sfx.suspension_hits.len());
                let clip = Arc::clone(&self.sfx.suspension_hits[idx]);
                self.play_exterior_one_shot_panned_bus(
                    clip,
                    gain,
                    1.0,
                    pan,
                    DistanceBus::ImpactRanged,
                );
            }
        }
    }

    /// Triggers a spatialized collision/prop impact sound (`pan` in `[-1.0, 1.0]`).
    /// For `ImpactAudioKind::HardWall`, uses retail's 20-step severity-graded `[IMPACT::RANGED]`
    /// pool (`RBR!0x004b2ed0`) when loaded, falling back to `impacts_hard`.
    pub fn trigger_impact(&mut self, intensity: f32, kind: ImpactAudioKind, pan: f32) {
        if self.muted {
            return;
        }
        let intensity = sanitize_f32(intensity, 0.0).clamp(0.0, 1.0);
        let pan = sanitize_f32(pan, 0.0).clamp(-1.0, 1.0);
        if intensity < 0.08 {
            return;
        }
        let eff_interior = self.effective_interior_view(self.last_interior_view);
        let gain = (0.28 + intensity * 0.62)
            * if eff_interior { 0.90 } else { 1.0 }
            * self.audio_ini.amp.impacts;
        if kind == ImpactAudioKind::HardWall && !self.sfx.impacts_ranged.is_empty() {
            // Rescale live impact intensity `[0.15..=1.0]` (`RA2-5`: light hits at `0.08..=0.15`
            // start at `power = 200.0` so `base = 0` reaches `01.wav..03.wav`, spanning all 20
            // `[IMPACT::RANGED]` clips `01..20` per `RBR!0x004b2ed0`).
            let norm = ((intensity - 0.15).max(0.0) / 0.85).clamp(0.0, 1.0);
            let power = 200.0 + norm * 3800.0;
            let jitter = self.next_idx(3);
            if let Some(idx) = Self::ranged_impact_index(power, jitter, self.sfx.impacts_ranged.len())
            {
                let clip = Arc::clone(&self.sfx.impacts_ranged[idx]);
                // Retail `RBR!0x004b2fe3`: `SetPitch(1.0f)` (`0x3f800000`), no pitch jitter.
                let pitch = 1.0;
                // `A3a-O2-3`: `CCollisionSnd` (`0x004b2ed0`) does not call `0x4d4870` (`1000 Hz` LP).
                self.play_stage_one_shot_bus(
                    clip,
                    gain,
                    pitch,
                    pan,
                    false,
                    DistanceBus::ImpactRanged,
                );
                return;
            }
        }
        // Retail `CCollisionSnd` (`RBR!0x004b2ed0`) routes active collision impacts through
        // `[SOUNDDEF::RANGED]` (`Volume = 1.0` in shipped `Ingame.ini`, whereas unused legacy
        // `HARDHIT`/`BRANCH`/`SOFTMETAL`/`MEDIUMHIT` sections carry `Volume = 0.0`, `A3-O1-3`).
        let dist_bus = DistanceBus::ImpactRanged;
        let fallback_len = {
            let pool = match kind {
                ImpactAudioKind::HardWall => &self.sfx.impacts_hard,
                ImpactAudioKind::WoodFence => &self.sfx.impacts_wood,
                ImpactAudioKind::PanelDetach => &self.sfx.impacts_panel,
                ImpactAudioKind::SoftBank => &self.sfx.impacts_soft,
            };
            if pool.is_empty() {
                self.sfx.impacts_hard.len()
            } else {
                pool.len()
            }
        };
        if fallback_len == 0 {
            // Retail `RBR!0x004b2460` (`A3-O4-5`): silent when no authored impact clips are loaded.
            return;
        }
        let idx = self.next_idx(fallback_len);
        let clip = {
            let pool = match kind {
                ImpactAudioKind::HardWall => &self.sfx.impacts_hard,
                ImpactAudioKind::WoodFence => &self.sfx.impacts_wood,
                ImpactAudioKind::PanelDetach => &self.sfx.impacts_panel,
                ImpactAudioKind::SoftBank => &self.sfx.impacts_soft,
            };
            let fallback = if pool.is_empty() {
                &self.sfx.impacts_hard
            } else {
                pool
            };
            Arc::clone(&fallback[idx])
        };
        let pitch = 0.88 + ((idx % 5) as f32) * 0.06;
        // `A3a-O2-3`: `CCollisionSnd` (`0x004b2c50..0x004b2ed0`) does not call `0x4d4870` (`1000 Hz` LP).
        self.play_stage_one_shot_bus(clip, gain, pitch, pan, false, dist_bus);
    }

    /// Triggers a retail birdstrike windscreen impact sound (`Audio/Impact/Glass/birdhit.wav`,
    /// `[IMPACT::VARIOUS]`, `RBR!0x005f7670` -> `0x004b2460`).
    ///
    /// Retail `0x005f7670` gates `CSigBirdstrike` strictly to `damage_level >= 2` (Reduced or
    /// Realistic; silent when Damage is Off/Safe), and plays at `pitch = 1.0` (`minDist = 3 m`,
    /// `maxDist = 5 m`).
    pub fn trigger_birdstrike(&mut self, damage_level: u8) -> bool {
        if self.muted || damage_level < 2 || self.sfx.impacts_birdstrike.is_empty() {
            return false;
        }
        let idx = self.next_idx(self.sfx.impacts_birdstrike.len());
        let clip = Arc::clone(&self.sfx.impacts_birdstrike[idx]);
        let gain = (0.78 * self.audio_ini.amp.impacts).clamp(0.0, 1.0);
        // Retail `RBR!0x004b2ca2..0x004b2cb5` (`A3a-O3-6`): `MinDistance = 3.0 m`, `MaxDistance = 5.0 m`,
        // no `0x004d4870` interior LP.
        self.play_stage_one_shot_bus(clip, gain, 1.0, 0.0, false, DistanceBus::Birdstrike);
        true
    }

    /// Returns true if at least one `[IMPACT::VARIOUS]` birdstrike clip (`birdhit.wav`) is loaded.
    #[must_use]
    pub fn has_birdstrike_clip(&self) -> bool {
        !self.sfx.impacts_birdstrike.is_empty()
    }

    /// Retail RBR (`RBR!0x004d6513..0x004d6560`, `A3a-O7-8`) has NO discrete water-entry
    /// one-shot (only the continuous `[wheel+0xc4]` `SkidWater` loop driven by `m_WaterSplashFlow`);
    /// kept as a no-op for API compatibility.
    pub fn trigger_water_splash(&self, _intensity: f32) {}

    /// Retail RBR (`A3-O4-5`) has no discrete celebratory crowd-cheer stinger (`Audio/Ambient/crowd.wav`
    /// is exclusively the continuous trackside crowd loop); kept as a no-op for API compatibility.
    pub fn trigger_crowd_cheer(&self, _intensity: f32) {}

    /// Triggers authentic wiper motor + up/down swish (`RBR!0x004ad490`: `CAR::WIPER`) using the
    /// last known view. Prefer `trigger_wiper_stroke_for_view` when a camera switch may coincide.
    ///
    /// Provenance: rbr_sse_non4gb:0x004ad490
    pub fn trigger_wiper_stroke(&mut self, moving_up: bool) {
        self.trigger_wiper_stroke_for_view(moving_up, self.last_interior_view);
    }

    /// Triggers authentic wiper motor + up/down swish (`RBR!0x004ad490`) for the explicit current
    /// `interior_view`; returns early outside the cabin matching `RBR!0x004ad4aa..0x004ad4b2` (`RA-12`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ad490
    pub fn trigger_wiper_stroke_for_view(&mut self, moving_up: bool, interior_view: bool) {
        self.last_interior_view = interior_view;
        let eff_interior = self.effective_interior_view(interior_view);
        if self.muted || !eff_interior {
            return;
        }
        if let Some(eng) = &self.sfx.wiper_eng {
            // Retail `RBR!0x004ad534..0x004ad55c` (`A3-O4-8`): `AMP::WiperEngine * SFX_VOL` directly.
            let g = self.audio_ini.amp.wiper_engine;
            if g > 1e-4 {
                self.play_one_shot(Arc::clone(eng), g, 1.0);
            }
        }
        let swipe = if moving_up {
            self.sfx.wiper_up.as_ref()
        } else {
            self.sfx.wiper_down.as_ref()
        };
        if let Some(clip) = swipe {
            let g = self.audio_ini.amp.wiper;
            if g > 1e-4 {
                self.play_one_shot(Arc::clone(clip), g, 1.0);
            }
        }
    }

    /// Updates continuous telemetry parameters from live vehicle physics & surface state
    /// (defaults 3D camera distance/cone to standard chase or interior mic positions).
    pub fn update_vehicle(
        &mut self,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        surface_type: SurfaceType,
        interior_view: bool,
    ) {
        self.update_vehicle_with_camera(
            vehicle,
            inputs,
            surface_type,
            interior_view,
            if interior_view { 0.5 } else { 4.5 },
            if interior_view { 0.0 } else { 15.0 },
        );
    }

    /// Updates continuous telemetry parameters including exact 3D camera distance (meters) and
    /// cone angle relative to the car rear/exhaust axis (`0` = behind exhaust, `180` = ahead of
    /// nose; `NGP.dll!0x100b435b`) for FMOD Studio 3D mic curves.
    pub fn update_vehicle_with_camera(
        &mut self,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        surface_type: SurfaceType,
        interior_view: bool,
        camera_distance_m: f32,
        camera_cone_deg: f32,
    ) {
        self.update_vehicle_detailed(
            vehicle,
            inputs,
            [surface_type; 4],
            interior_view,
            camera_distance_m,
            camera_cone_deg,
            0.0,
        );
    }

    /// Full-fidelity vehicle telemetry update carrying per-wheel surface types (`[FL, FR, RL, RR]`),
    /// per-wheel angular tread speeds (with NO road-speed floor so locked wheels report `0 km/h`),
    /// starter/ignition state, and lateral listener `source_pan`.
    ///
    /// Always safe to call while muted: keeps telemetry and edge-detection baselines (`water_depth`,
    /// `broken_props_count`) current while suppressing one-shots and holding `master_volume = 0.0`.
    #[allow(clippy::too_many_arguments)]
    pub fn update_vehicle_detailed(
        &mut self,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        wheel_surface_types: [SurfaceType; 4],
        interior_view: bool,
        camera_distance_m: f32,
        camera_cone_deg: f32,
        source_pan: f32,
    ) {
        let pan = sanitize_f32(source_pan, 0.0).clamp(-1.0, 1.0);
        let default_pans = if interior_view {
            [-0.55, 0.55, -0.55, 0.55]
        } else {
            [pan; 4]
        };
        self.update_vehicle_spatial_3d(
            vehicle,
            inputs,
            wheel_surface_types,
            interior_view,
            camera_distance_m,
            camera_cone_deg,
            pan,
            default_pans,
            f32::NAN,
            [f32::NAN; 4],
        );
    }

    /// Full-fidelity spatial vehicle telemetry update carrying explicit listener-relative per-wheel
    /// stereo pans (`[FL, FR, RL, RR]` from `compute_wheel_pans`, matching `0x1400094b0` & `NGP!0x100b4290`).
    ///
    /// Provenance: ngp_dll:0x100b4290, ngpfmod_daemon_x64:0x1400094b0
    #[allow(clippy::too_many_arguments)]
    pub fn update_vehicle_spatial(
        &mut self,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        wheel_surface_types: [SurfaceType; 4],
        interior_view: bool,
        camera_distance_m: f32,
        camera_cone_deg: f32,
        source_pan: f32,
        wheel_pans: [f32; 4],
    ) {
        self.update_vehicle_spatial_3d(
            vehicle,
            inputs,
            wheel_surface_types,
            interior_view,
            camera_distance_m,
            camera_cone_deg,
            source_pan,
            wheel_pans,
            f32::NAN,
            [f32::NAN; 4],
        );
    }

    /// Full-fidelity 3D spatial vehicle telemetry update carrying explicit `[-180°, +180°]`
    /// listener-relative azimuths for car chassis and all 4 physics wheel positions (`A3a-O7-1`/`A3b-O7-2`).
    #[allow(clippy::too_many_arguments)]
    pub fn update_vehicle_spatial_3d(
        &mut self,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        wheel_surface_types: [SurfaceType; 4],
        interior_view: bool,
        camera_distance_m: f32,
        camera_cone_deg: f32,
        source_pan: f32,
        wheel_pans: [f32; 4],
        source_azimuth_deg: f32,
        wheel_azimuths_deg: [f32; 4],
    ) {
        self.mailbox.try_reclaim_off_thread();
        self.last_interior_view = interior_view;
        self.last_in_replay = false;
        let eff_interior = self.effective_interior_view(interior_view);
        self.last_throttle = sanitize_f32(inputs.throttle, 0.0).clamp(0.0, 1.0);

        let speed_mps = sanitize_f32(vehicle.linear_vel_phys.length(), 0.0).clamp(0.0, 150.0);
        let mut grounded = 0usize;
        let mut slip_sum = 0.0f32;
        let mut wheel_speeds_kmh = [0.0f32; 4];
        let mut wheel_grounded = [false; 4];
        let mut wheel_slips = [0.0f32; 4];
        let mut wheel_normal_loads_n = [0.0f32; 4];
        let mut wheel_slip_vels_mps = [0.0f32; 4];
        let mut wheel_hub_speeds_mps = [0.0f32; 4];
        let mut wheel_surface_ids = [0u8; 4];
        let mut wheel_bump_vel_mps = [0.0f32; 4];
        let mut wheel_surfaces = [SurfaceAudioClass::Gravel; 4];
        let mut wheel_broken_omega = [0.0f32; 4];
        let mut wheel_omega_sum = 0.0f32;
        let mut squeek_pan: Option<f32> = None;

        for (i, w) in vehicle.wheels.iter().enumerate() {
            let r_eff = sanitize_f32(w.effective_radius_m, 0.315).clamp(0.15, 0.65);
            let omega = sanitize_f32(w.angular_velocity, 0.0).abs();
            wheel_omega_sum += omega;
            if !vehicle.damage.driveshaft_intact[i] {
                wheel_broken_omega[i] = omega;
            }
            // Authentic per-wheel linear tread speed (`0.0` when locked!).
            let tread_mps = (omega * r_eff).clamp(0.0, 100.0);
            wheel_speeds_kmh[i] = (tread_mps * 3.6).clamp(0.0, 350.0);
            wheel_grounded[i] = w.grounded;
            wheel_surface_ids[i] = w.surface_id;
            wheel_bump_vel_mps[i] = sanitize_f32(w.compression_vel, 0.0).clamp(0.0, 50.0);
            wheel_surfaces[i] = SurfaceAudioClass::from_surface_type(wheel_surface_types[i]);
            if w.grounded {
                grounded += 1;
                if eff_interior
                    && squeek_pan.is_none()
                    && sanitize_f32(w.compression_vel, 0.0).abs() >= 1.0
                {
                    squeek_pan = Some(wheel_pans[i]);
                }
                let sr = sanitize_f32(w.slip_ratio, 0.0).abs();
                let sa = sanitize_f32(w.slip_angle, 0.0).abs();
                // Dimensionless retail `CTireSnd::Update` slip magnitude (`1.0` = peak traction,
                // `> tarmac/loose threshold` = skidding, `>= 2.0` = full skid per `RBR!0x004d61eb`).
                let slip_norm = (sr / 0.12).hypot(sa / 0.14).clamp(0.0, 4.0);
                wheel_slips[i] = slip_norm;
                wheel_normal_loads_n[i] = sanitize_f32(w.normal_load, 0.0).clamp(0.0, 30_000.0);
                // Exact `RBR!0x00532ae1..0x00532f6c` (`A3a-O5-4`): `[wheel+0x444]` hub ground speed
                // and `[wheel+0x440]` angular slip velocity `|v_hub_x / R - omega|` in rad/s.
                let has_live_hub = w.hub_speed_mps.is_finite() && w.hub_speed_mps > 0.0;
                let hub_mps = if has_live_hub {
                    w.hub_speed_mps.clamp(0.0, 150.0)
                } else {
                    speed_mps
                };
                wheel_hub_speeds_mps[i] = hub_mps;
                // `R1-A3a-2`: When live `VehicleSim` populates `hub_speed_mps > 0` and
                // `audio_slip_vel_rads >= 0` (including exact `0.0` during pure lateral slide
                // `v_long = 0, omega = 0` or pure longitudinal rolling), use `w.audio_slip_vel_rads`
                // directly without overwriting it with total `|v_hub|/R`.
                let slip_rads = if w.audio_slip_vel_rads.is_finite()
                    && (w.audio_slip_vel_rads > 0.0
                        || (has_live_hub && w.audio_slip_vel_rads >= 0.0))
                {
                    w.audio_slip_vel_rads
                } else {
                    ((hub_mps / r_eff) - omega).abs()
                };
                wheel_slip_vels_mps[i] = slip_rads.clamp(0.0, 500.0);
                slip_sum += (slip_norm * 0.5).clamp(0.0, 1.0);
            }
        }
        let grounded_ratio = grounded as f32 / 4.0;
        let avg_slip = if grounded > 0 {
            (slip_sum / grounded as f32).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let tyre_slip = avg_slip * (speed_mps / 4.5).clamp(0.0, 1.0);
        let avg_wheel_kmh =
            0.25 * (wheel_speeds_kmh[0] + wheel_speeds_kmh[1] + wheel_speeds_kmh[2] + wheel_speeds_kmh[3]);
        let boost_norm = sanitize_f32(vehicle.turbo_spool, 0.0)
            .max((sanitize_f32(vehicle.boost_bar, 0.0) / 2.2).clamp(0.0, 1.0))
            .clamp(0.0, 1.0);
        // Retail `NGP.dll!0x100b373a..0x100b377d` & `NgpFmodDaemon.exe!0x14000ab2b` (`A3-O2-2`):
        // FMOD `event:/turbo` `boost` is absolute intake pressure normalized by `101300 * 3`
        // (`~0.333` at atmospheric idle on turbo cars, `0.0` on naturally aspirated cars).
        let fmod_boost_norm = if vehicle.has_turbo {
            ((sanitize_f32(vehicle.intake_pressure_pa, 101_300.0) / 101_300.0) / 3.0)
                .clamp(0.0, 1.0)
        } else {
            0.0
        };

        let water_depth = (sanitize_f32(vehicle.water_depth_m, 0.0) / 0.45).clamp(0.0, 1.0);
        self.prev_water_depth = water_depth;

        if vehicle.broken_props_count > self.prev_broken_props {
            if !self.muted {
                let pan = if vehicle.broken_props_count.is_multiple_of(2) {
                    -0.35
                } else {
                    0.35
                };
                self.trigger_impact(
                    (speed_mps / 18.0).clamp(0.45, 1.0),
                    ImpactAudioKind::WoodFence,
                    pan,
                );
            }
            self.prev_broken_props = vehicle.broken_props_count;
        } else if vehicle.broken_props_count < self.prev_broken_props {
            // Re-sync baseline automatically if stage physics reset independently.
            self.prev_broken_props = vehicle.broken_props_count;
        }

        // Retail `RBR!0x004ac2c0` -> `0x004d7700`: interior-only chassis/suspension squeak
        // (`|compression_vel| >= 1.0 m/s`, `10%` roll, pitch `0.5f`).
        if let Some(pan) = squeek_pan
            && !self.muted
            && !self.sfx.squeeks.is_empty()
            && self.next_idx(10) == 0
        {
            self.trigger_suspension_squeek(pan);
        }

        // Retail `RBR!0x004ad1c0`: one-shot engine bay fire ignition on rising edge.
        if vehicle.damage.engine_fire_triggered && !self.prev_engine_fire && !self.muted {
            self.trigger_engine_fire();
        }
        self.prev_engine_fire = vehicle.damage.engine_fire_triggered;

        // Retail `RBR!0x004b2d10` (`[IMPACT::GLASS]`) & `0x004b2df0` (`[IMPACT::SHATTER]`):
        // fire windscreen crack on threshold crossings (`0.20 / 0.55`) and shatter on severe
        // windscreen failure (`>= 0.90`) or heavy impact impulse `> 5000 N·s` (`0x004b29ad`).
        let ws = sanitize_f32(vehicle.damage.windshield_damage, 0.0).clamp(0.0, 1.0);
        let heavy_shatter = sanitize_f32(vehicle.last_impact_impulse_ns, 0.0) > 5000.0;
        let mut fired_shatter = false;
        if !self.muted && ws > self.prev_windshield_damage + 1e-3 {
            if ws >= 0.90 && self.prev_windshield_damage < 0.90 {
                self.trigger_glass_shatter(source_pan);
                fired_shatter = true;
            } else if (ws >= 0.20 && self.prev_windshield_damage < 0.20)
                || (ws >= 0.55 && self.prev_windshield_damage < 0.55)
            {
                self.trigger_glass_crack(source_pan);
            }
        }
        if !self.muted && heavy_shatter && !self.prev_heavy_shatter_impulse && !fired_shatter {
            self.trigger_glass_shatter(source_pan);
        }
        self.prev_windshield_damage = ws;
        self.prev_heavy_shatter_impulse = heavy_shatter;

        // Lock-free continuous mechanical-damage RT parameters (`cooler.wav`, broken driveshaft
        // clicks `RBR!0x004d7590`, and torque-overload pop-out dogring rattle `RBR!0x004ae510 ->
        // 0x004b1086 -> 0x004d3510`, `A3-O4-1`).
        let popout_rads = sanitize_f32(vehicle.gear_popout_rattle_rads, 0.0).max(0.0);
        let gbx_health = sanitize_f32(vehicle.gearbox_health, 1.0).clamp(0.0, 1.0);
        let (dogring_rattle_freq_hz, dogring_rattle_vol) = if popout_rads > 0.0 {
            // `0x004ae542`: `propshaft_omega * (1/(2*pi)) * 0.5`; `0x004ae565`: `[edi+0x560]` = `gbx_health`.
            (popout_rads * std::f32::consts::FRAC_1_PI * 0.25, gbx_health)
        } else {
            (0.0, 0.0)
        };
        self.shared_params.set_car_extras(CarAudioExtras {
            radiator_leak_01: sanitize_f32(vehicle.damage.radiator_damage, 0.0).clamp(0.0, 1.0),
            wheel_broken_omega,
            dogring_rattle_freq_hz,
            dogring_rattle_vol,
        });

        let scrape_intensity = if vehicle.body_contact_count > 0 && speed_mps > 1.5 {
            ((speed_mps - 1.5) / 16.0).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dominant_surf = wheel_grounded
            .iter()
            .zip(wheel_surfaces.iter())
            .find_map(|(&g, &s)| g.then_some(s))
            .unwrap_or(wheel_surfaces[0]);
        let any_gravel_grounded = wheel_grounded
            .iter()
            .zip(wheel_surfaces.iter())
            .any(|(&g, &s)| g && matches!(s, SurfaceAudioClass::Gravel));
        let gravel_debris_rate = if any_gravel_grounded {
            (((speed_mps - 3.0) / 26.0).clamp(0.0, 1.0) * (0.45 + tyre_slip * 0.85)).clamp(0.0, 1.0)
        } else {
            0.0
        };

        let (gear_grind_intensity, gear_grind_pitch) = if self.muted || self.gear_grind_volume <= 1e-4 {
            self.crunch_pulse_frames = 0;
        self.crunch_pulse_amp = 0.0;
            (0.0, 1.0)
        } else if vehicle.gear_grinding && vehicle.gear_grind_intensity > 1e-4 {
            self.crunch_pulse_frames = 0;
        self.crunch_pulse_amp = 0.0;
            (
                (sanitize_f32(vehicle.gear_grind_intensity, 0.0) * self.gear_grind_volume)
                    .clamp(0.0, 1.0),
                sanitize_f32(vehicle.gear_grind_pitch, 1.0).clamp(0.5, 2.0),
            )
        } else if vehicle.last_shift_crunched {
            // Brief 10-frame (~160 ms) metallic crunch pulse scaled by `RBR!0x00509210` amplitude.
            let amp = sanitize_f32(vehicle.last_crunch_amplitude, 0.75).clamp(0.20, 1.0);
            self.crunch_pulse_frames = 10;
            self.crunch_pulse_amp = amp;
            ((amp * self.gear_grind_volume).clamp(0.0, 1.0), 1.05)
        } else if self.crunch_pulse_frames > 0 {
            self.crunch_pulse_frames -= 1;
            let frac = f32::from(self.crunch_pulse_frames) / 10.0;
            (
                (self.crunch_pulse_amp * frac * self.gear_grind_volume).clamp(0.0, 1.0),
                0.95,
            )
        } else {
            (0.0, 1.0)
        };

        let cur_gen = self.mailbox.current_generation();
        self.shared_params.store_with_gen(
            AudioVehicleParams {
                engine_rpm: sanitize_f32(vehicle.engine_rpm, 1100.0),
                throttle: self.last_throttle,
                brake: sanitize_f32(inputs.brake, 0.0).clamp(0.0, 1.0),
                speed_mps,
                boost_norm,
                has_fmod_boost: true,
                fmod_boost_norm,
                wheel_speed_kmh: avg_wheel_kmh,
                gear_idx: vehicle.gear_idx as i32,
                camera_distance_m: sanitize_f32(camera_distance_m, 4.5).clamp(0.0, 1500.0),
                camera_cone_deg: sanitize_f32(camera_cone_deg, 0.0).clamp(0.0, 180.0),
                tyre_slip,
                grounded_ratio,
                scrape_intensity,
                gear_grind_intensity,
                gear_grind_pitch,
                water_depth,
                road_wetness: sanitize_f32(vehicle.road_wetness, 0.0).clamp(0.0, 1.0),
                rain_intensity: self.rain_intensity,
                wind_ambient: self.wind_ambient,
                crowd_level: self.crowd_level,
                gravel_debris_rate,
                wall_reflection_l: self.wall_reflection_l,
                wall_reflection_r: self.wall_reflection_r,
                refl_dist_l_m: self.refl_dist_l_m,
                refl_dist_r_m: self.refl_dist_r_m,
                has_dls_refl_distances: self.has_dls_refl_distances,
                doppler_ratio: self.doppler_ratio,
                tv_cam_active: self.tv_cam_active,
                heli_level: self.heli_level,
                heli_use_cockpit_clip: self.heli_use_cockpit_clip,
                dc_ambient_slot: self.dc_ambient_slot,
                service_ambience_level: self.service_ambience_level,
                surface_class: dominant_surf,
                interior_view: eff_interior,
                music_mode: self.music_mode,
                vehicle_paused: self.vehicle_paused,
                master_volume: if self.muted { 0.0 } else { 0.85 },
                has_per_wheel_state: true,
                wheel_speeds_kmh,
                wheel_grounded,
                wheel_surfaces,
                wheel_slips,
                wheel_normal_loads_n,
                wheel_slip_vels_mps,
                tarmac_skid_threshold: self.tarmac_skid_threshold,
                loose_skid_threshold: self.loose_skid_threshold,
                engine_min_rpm: self.engine_min_rpm,
                wheel_pans,
                replay_track_idx: self.active_replay_track_idx,
                starter_active: vehicle.starter_active,
                engine_running: !vehicle.stalled
                    && sanitize_f32(vehicle.engine_rpm, 0.0) >= self.engine_min_rpm,
                source_pan: sanitize_f32(source_pan, 0.0).clamp(-1.0, 1.0),
                // Retail `RBR!0x004ac220` (`CSigHingedBody` open/flapping `state == 1`) +
                // `0x004ac260` (detached `state == 2`): bleed unfiltered engine PCM into affected ear.
                door_detached_l: vehicle
                    .damage
                    .panel_state(rbr_formats::sgc::SgcDetachablePanelKind::DoorLeft)
                    >= 1,
                door_detached_r: vehicle
                    .damage
                    .panel_state(rbr_formats::sgc::SgcDetachablePanelKind::DoorRight)
                    >= 1,
                all_wheels_offroad: vehicle.wheels.iter().all(|w| {
                    w.grounded && is_offroad_material_id(u32::from(w.surface_id), w.surface_type)
                }),
                battery_health: sanitize_f32(vehicle.damage.battery_health, 1.0).clamp(0.0, 1.0),
                engine_cam_scale: self.engine_cam_scale,
                in_replay: false,
                wheel_surface_ids,
                wheel_bump_vel_mps,
                is_rally_school: self.is_rally_school,
                has_turbo_telemetry: true,
                turbo_omega_rad_s: if vehicle.has_turbo {
                    (sanitize_f32(vehicle.turbo_rpm, 0.0).max(0.0)
                        * (std::f32::consts::TAU / 60.0))
                        .clamp(0.0, 25_000.0)
                } else {
                    0.0
                },
                // Exact `RBR!0x00517e51..0x00517e5e` (`R1-A3a-3`): `[0x41954] turbo_load` is
                // absolute intake pressure in atmospheres (`intake_pressure_pa / 101_300.0`),
                // NOT pre-clamped `turbo_spool` — `CDXTurbo` clamps only the final product.
                turbo_load: if vehicle.has_turbo {
                    sanitize_f32(vehicle.intake_pressure_pa, 101_300.0).max(0.0) / 101_300.0
                } else {
                    0.0
                },
                has_trans_telemetry: true,
                trans_omega_in_rad_s: sanitize_f32(vehicle.engine_rpm, 0.0).max(0.0)
                    * (std::f32::consts::TAU / 60.0),
                // Exact `RBR!0x004ae640` (`A3a-O5-2`): `[ebp+0x08]` is raw wheel average omega
                // `[car+0x384]` (NO `* 4.1`), paired with active `GearList[gear].Pinion` and
                // `FinalDrive.Pinion` (default `9`).
                trans_omega_out_rad_s: wheel_omega_sum * 0.25,
                trans_teeth_1: vehicle.trans_gear_pinion_teeth,
                trans_teeth_2: vehicle.trans_final_drive_pinion_teeth.max(1),
                // Exact `RBR!0x005093b9..0x005095f1` / `NGP!0x100473b0..0x1004755d` (`R1-A3a-2`):
                // transmitted clutch torque (`0.0` in Neutral or disengaged clutch), NOT flywheel torque.
                trans_torque_nm: sanitize_f32(vehicle.transmitted_clutch_torque_nm, 0.0).abs(),
                has_wheel_hub_speeds: true,
                wheel_hub_speeds_mps,
                source_azimuth_deg,
                wheel_azimuths_deg,
                cyl_firing: vehicle.cyl_firing,
                water_splash_flow: vehicle
                    .water_splash_flow
                    .map(|f| sanitize_f32(f, 0.0).clamp(0.0, 1.0)),
                stage_elapsed_s: self.stage_elapsed_s,
            },
            cur_gen,
        );
    }

        /// Updates continuous engine and tyre roll audio from a full recorded replay telemetry frame
    /// (preserving gear, brake, per-wheel spin/surfaces, 3D camera distance/cone, Doppler, and pan).
    pub fn update_replay_frame(&mut self, frame: &ReplayAudioFrame) {
        self.mailbox.try_reclaim_off_thread();
        self.last_interior_view = frame.interior_view;
        self.last_in_replay = true;
        self.vehicle_paused = frame.paused;
        let rpm = sanitize_f32(frame.engine_rpm, 1100.0).clamp(0.0, 20_000.0);
        let throttle = sanitize_f32(frame.throttle, 0.0).clamp(0.0, 1.0);
        let brake = sanitize_f32(frame.brake, 0.0).clamp(0.0, 1.0);
        let speed_mps = sanitize_f32(frame.speed_mps, 0.0).abs().clamp(0.0, 150.0);
        self.last_throttle = throttle;

        let wheel_speeds_kmh = frame
            .wheel_speeds_kmh
            .map(|w| sanitize_f32(w, 0.0).abs().clamp(0.0, 350.0));
        let avg_wheel_kmh =
            0.25 * (wheel_speeds_kmh[0] + wheel_speeds_kmh[1] + wheel_speeds_kmh[2] + wheel_speeds_kmh[3]);
        let grounded_cnt = frame.wheel_grounded.iter().filter(|&&g| g).count();
        let grounded_ratio = grounded_cnt as f32 / 4.0;
        let dominant_surf = frame
            .wheel_grounded
            .iter()
            .zip(frame.wheel_surfaces.iter())
            .find_map(|(&g, &s)| g.then_some(s))
            .unwrap_or(frame.wheel_surfaces[0]);

        let mut wheel_slips = [0.0f32; 4];
        let mut wheel_normal_loads_n = [0.0f32; 4];
        let mut wheel_slip_vels_mps = [0.0f32; 4];
        let mut wheel_hub_speeds_mps = [0.0f32; 4];
        let mut replay_slip_sum = 0.0f32;
        for i in 0..4 {
            if frame.wheel_grounded[i] {
                let tread_mps = wheel_speeds_kmh[i] / 3.6;
                let dv = (tread_mps - speed_mps).abs();
                wheel_hub_speeds_mps[i] = speed_mps;
                // `A3a-O5-4`: angular slip velocity `|(v_hub_x / R) - omega|` in rad/s.
                wheel_slip_vels_mps[i] = (dv / 0.315).clamp(0.0, 500.0);
                let denom = speed_mps.max(tread_mps);
                let slip_ratio = if denom > 1.5 {
                    (dv / denom).clamp(0.0, 1.5)
                } else {
                    0.0
                };
                wheel_slips[i] = (slip_ratio / 0.12).clamp(0.0, 4.0);
                wheel_normal_loads_n[i] = 3200.0;
                replay_slip_sum += (wheel_slips[i] * 0.5).clamp(0.0, 1.0);
            }
        }
        let replay_tyre_slip = if grounded_cnt > 0 {
            (replay_slip_sum / grounded_cnt as f32).clamp(0.0, 1.0)
        } else {
            0.0
        };
        // Exact `RBR!0x004d8290..0x004d831d -> 0x004d7330` (`A3a-O2-4`): `CTireSnd::Update` runs
        // `IMPACT::GRUS` during Replay mode too (paused only when `[edx+0x728] == 0xa`).
        let any_gravel_grounded = frame
            .wheel_grounded
            .iter()
            .zip(frame.wheel_surfaces.iter())
            .any(|(&g, &s)| g && matches!(s, SurfaceAudioClass::Gravel));
        let replay_gravel_debris_rate = if any_gravel_grounded {
            (((speed_mps - 3.0) / 26.0).clamp(0.0, 1.0) * (0.45 + replay_tyre_slip * 0.85))
                .clamp(0.0, 1.0)
        } else {
            0.0
        };

        let cur_gen = self.mailbox.current_generation();
        self.shared_params.store_with_gen(
            AudioVehicleParams {
                engine_rpm: rpm,
                throttle,
                brake,
                speed_mps,
                boost_norm: if frame.has_turbo {
                    ((rpm - 3200.0) / 4200.0).clamp(0.0, 1.0) * throttle
                } else {
                    0.0
                },
                has_fmod_boost: true,
                fmod_boost_norm: if frame.has_turbo {
                    let gauge = ((rpm - 3200.0) / 4200.0).clamp(0.0, 1.0) * throttle;
                    (((101_300.0 + gauge * 200_000.0) / 101_300.0) / 3.0).clamp(0.0, 1.0)
                } else {
                    0.0
                },
                wheel_speed_kmh: avg_wheel_kmh,
                gear_idx: frame.gear_idx,
                camera_distance_m: sanitize_f32(frame.camera_distance_m, 4.5).clamp(0.0, 1500.0),
                camera_cone_deg: sanitize_f32(frame.camera_cone_deg, 0.0).clamp(0.0, 180.0),
                tyre_slip: replay_tyre_slip,
                grounded_ratio,
                scrape_intensity: 0.0,
                gear_grind_intensity: 0.0,
                gear_grind_pitch: 1.0,
                water_depth: 0.0,
                road_wetness: 0.0,
                rain_intensity: self.rain_intensity,
                wind_ambient: self.wind_ambient,
                crowd_level: self.crowd_level,
                gravel_debris_rate: replay_gravel_debris_rate,
                wall_reflection_l: self.wall_reflection_l,
                wall_reflection_r: self.wall_reflection_r,
                refl_dist_l_m: self.refl_dist_l_m,
                refl_dist_r_m: self.refl_dist_r_m,
                has_dls_refl_distances: self.has_dls_refl_distances,
                doppler_ratio: sanitize_f32(frame.doppler_ratio, 1.0).clamp(0.70, 1.40),
                tv_cam_active: self.tv_cam_active,
                heli_level: self.heli_level,
                heli_use_cockpit_clip: self.heli_use_cockpit_clip,
                dc_ambient_slot: self.dc_ambient_slot,
                service_ambience_level: self.service_ambience_level,
                surface_class: dominant_surf,
                interior_view: frame.interior_view,
                music_mode: self.music_mode,
                vehicle_paused: frame.paused,
                // `A3-O3-3`: match `MixerState::new` / `update_vehicle_spatial` / `set_muted(false)`
                // (`0.85`); retail RBR & NGP apply no `-0.53 dB` replay-only master attenuation.
                master_volume: if self.muted { 0.0 } else { 0.85 },
                has_per_wheel_state: true,
                wheel_speeds_kmh,
                wheel_grounded: frame.wheel_grounded,
                wheel_surfaces: frame.wheel_surfaces,
                wheel_slips,
                wheel_normal_loads_n,
                wheel_slip_vels_mps,
                tarmac_skid_threshold: self.tarmac_skid_threshold,
                loose_skid_threshold: self.loose_skid_threshold,
                engine_min_rpm: self.engine_min_rpm,
                wheel_pans: frame.wheel_pans,
                replay_track_idx: self.active_replay_track_idx,
                starter_active: false,
                engine_running: rpm >= self.engine_min_rpm,
                source_pan: sanitize_f32(frame.source_pan, 0.0).clamp(-1.0, 1.0),
                door_detached_l: frame.door_open_l,
                door_detached_r: frame.door_open_r,
                all_wheels_offroad: frame.all_wheels_offroad,
                battery_health: 1.0,
                engine_cam_scale: self.engine_cam_scale,
                in_replay: true,
                wheel_surface_ids: frame.wheel_surface_ids,
                wheel_bump_vel_mps: frame
                    .wheel_bump_vel_mps
                    .map(|v| sanitize_f32(v, 0.0).clamp(0.0, 20.0)),
                is_rally_school: self.is_rally_school,
                has_turbo_telemetry: true,
                turbo_omega_rad_s: if frame.has_turbo {
                    (((rpm - 3200.0) / 4200.0).clamp(0.0, 1.0) * throttle) * 13_000.0
                } else {
                    0.0
                },
                turbo_load: if frame.has_turbo {
                    let gauge = ((rpm - 3200.0) / 4200.0).clamp(0.0, 1.0) * throttle;
                    (101_300.0 + gauge * 200_000.0) / 101_300.0
                } else {
                    0.0
                },
                has_trans_telemetry: true,
                trans_omega_in_rad_s: rpm * (std::f32::consts::TAU / 60.0),
                // `A3a-O5-2`: raw wheel avg omega (`speed_mps / 0.315`), per-gear pinion, diff pinion 9.
                trans_omega_out_rad_s: speed_mps / 0.315,
                trans_teeth_1: mixer::default_retail_gear_pinion(frame.gear_idx),
                trans_teeth_2: 9,
                // `R1-A3a-2`: Neutral (`gear_idx == 1`) transmits zero torque through the gearbox.
                trans_torque_nm: if frame.gear_idx != 1 && (speed_mps > 0.0 || throttle > 0.0) {
                    (0.15 + 0.85 * throttle) * 450.0
                } else {
                    0.0
                },
                has_wheel_hub_speeds: true,
                wheel_hub_speeds_mps,
                source_azimuth_deg: frame.source_azimuth_deg,
                wheel_azimuths_deg: frame.wheel_azimuths_deg,
                cyl_firing: [true; 4],
                water_splash_flow: [0.0; 4],
                stage_elapsed_s: self.stage_elapsed_s,
            },
            cur_gen,
        );
        self.shared_params.set_car_extras(CarAudioExtras::default());
    }

    /// Legacy compatibility wrapper for minimal replay telemetry callers.
    pub fn update_replay(
        &mut self,
        engine_rpm: f32,
        throttle: f32,
        speed_mps: f32,
        interior_view: bool,
        paused: bool,
    ) {
        // `A3a-O1-1`: Match `update_replay_frame` (`speed_mps.abs()`) so reverse speed does not
        // zero `wheel_speeds_kmh` while `speed_mps` is `10.0` (which caused false locked-wheel skids).
        let kmh = sanitize_f32(speed_mps, 0.0).abs().clamp(0.0, 150.0) * 3.6;
        self.update_replay_frame(&ReplayAudioFrame {
            engine_rpm,
            throttle,
            brake: 0.0,
            speed_mps,
            gear_idx: 2,
            wheel_speeds_kmh: [kmh; 4],
            wheel_grounded: [true; 4],
            wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
            interior_view,
            paused,
            camera_distance_m: if interior_view { 0.5 } else { 4.5 },
            camera_cone_deg: if interior_view { 0.0 } else { 15.0 },
            doppler_ratio: self.doppler_ratio,
            source_pan: 0.0,
            wheel_pans: [-0.55, 0.55, -0.55, 0.55],
            source_azimuth_deg: f32::NAN,
            wheel_azimuths_deg: [f32::NAN; 4],
            has_turbo: false,
            all_wheels_offroad: false,
            door_open_l: false,
            door_open_r: false,
            wheel_surface_ids: [0; 4],
            wheel_bump_vel_mps: [0.0; 4],
        });
    }

    /// Dispatches discrete stage gameplay & mechanical events into authored FMOD discrete graphs,
    /// legacy one-shot SFX fallbacks (only when the bank event is missing), and co-driver voice clips.
    ///
    /// Provenance: rbr_sse_non4gb:0x00577550
    pub fn handle_stage_events(&mut self, events: &[StageEvent]) {
        if self.muted {
            return;
        }
        for ev in events {
            match ev {
                StageEvent::CountdownBeep(digit) => {
                    let idx = usize::from(*digit).min(3);
                    if let Some(clip) = &self.sfx.countdown[idx] {
                        self.play_one_shot(Arc::clone(clip), 0.78, 1.0);
                    } else {
                        self.play_one_shot(
                            Arc::clone(&self.sfx.countdown_fallback[idx]),
                            0.7,
                            1.0,
                        );
                    }
                }
                StageEvent::FalseStart { .. }
                | StageEvent::CallForHelpReset { .. }
                | StageEvent::SpareTyreChanged { .. }
                | StageEvent::SplitCrossed { .. }
                | StageEvent::StageFinished { .. } => {
                    // Retail `RichardBurnsRally_SSE.exe` (`A3-O4-5`) plays no arcade chimes or
                    // crowd-cheer stingers on false starts, resets, splits, or stage finish.
                }
                StageEvent::PaceNoteAudio { clips, .. } => {
                    // Push bounded individual clips (no Vec allocation dropped on RT thread).
                    for path in clips.iter().take(MAX_CODRIVER_QUEUE) {
                        if let Some(c) = self.load_or_cache_codriver(path) {
                            self.mailbox
                                .push_bounded(AudioCommand::EnqueueCodriverClip(c));
                        }
                    }
                }
                StageEvent::DamageSpeech(kind) => {
                    // Retail `RBR!0x004ab95c`: suppress damage callouts in Replay mode;
                    // `RBR!0x004dd4d0` inserts `Damage` priority ahead of queued `PaceNote`s.
                    // `NGP.dll!0x100ff001` & `0x100ff07b` unconditionally patch `RBR!0x004ae3c4`
                    // (`6 -> 7`, `weve_got_fire`) and `RBR!0x004ae2ef` (`7 -> 6`, `sus_broke`) at
                    // load time, fixing vanilla 1.02's swap (`A4-O3-3`).
                    let retail_idx = kind.index();
                    if !self.last_in_replay
                        && self.music_mode != MusicMode::Replay
                        && let Some(clip) = &self.sfx.damage_speech[retail_idx]
                    {
                        self.mailbox.push_bounded(AudioCommand::EnqueueSpeechClip {
                            clip: Arc::clone(clip),
                            priority: SpeechPriority::Damage,
                            gain: 0.92,
                            purge_queue: false,
                        });
                    }
                }
                StageEvent::IncidentSpeech(kind) => {
                    // Retail `RBR!0x00577567`: suppress incident callouts in Replay mode.
                    // Retail `CRallyIncidentSnd` (`RBR!0x004b7d10`): clears/stops `CDXSpeech` and
                    // formats `snd_chopper.wav` into a stack buffer without ever calling Enqueue.
                    if !self.last_in_replay && self.music_mode != MusicMode::Replay {
                        match kind {
                            IncidentSpeechKind::SpectatorChopper => {
                                self.clear_codriver_queue();
                            }
                            IncidentSpeechKind::SendHeli => {
                                if let Some(clip) = self.sfx.incident_sendheli.as_ref().map(Arc::clone) {
                                    self.mailbox.push_bounded(AudioCommand::EnqueueSpeechClip {
                                        clip,
                                        priority: SpeechPriority::Incident,
                                        gain: 0.95,
                                        purge_queue: false,
                                    });
                                }
                            }
                            IncidentSpeechKind::WrongWay => {
                                if !self.sfx.incident_wrong_way.is_empty() {
                                    let idx = self.next_idx(self.sfx.incident_wrong_way.len());
                                    let clip = Arc::clone(&self.sfx.incident_wrong_way[idx]);
                                    self.mailbox.push_bounded(AudioCommand::EnqueueSpeechClip {
                                        clip,
                                        priority: SpeechPriority::Incident,
                                        gain: 0.95,
                                        purge_queue: false,
                                    });
                                }
                            }
                        }
                    }
                }
                StageEvent::ImpactReaction { intensity } => {
                    // Retail `CCollisionSnd` (`RBR!0x004b29d7..0x004b2a17`): interior view only,
                    // suppressed in Replay mode, purges active/queued speech, scaled by
                    // `audio.ini[AMP::SOUNDS].ImpactScreams` (0.5).
                    if !self.last_in_replay
                        && self.music_mode != MusicMode::Replay
                        && self.effective_interior_view(self.last_interior_view)
                        && !self.sfx.impact_speech.is_empty()
                    {
                        let inten = sanitize_f32(*intensity, 0.5).clamp(0.25, 1.0);
                        let gain = (0.75 + 0.25 * inten) * self.audio_ini.amp.impact_screams;
                        if gain > 1e-4 {
                            let idx = self.next_idx(self.sfx.impact_speech.len());
                            let clip = Arc::clone(&self.sfx.impact_speech[idx]);
                            self.mailbox.push_bounded(AudioCommand::PlayImpactReaction {
                                clip,
                                gain,
                            });
                        }
                    }
                }
                StageEvent::GearChanged { new_gear, .. } => {
                    if self
                        .fmod_oneshots
                        .as_ref()
                        .is_some_and(FmodOneShotBank::has_gear_event)
                    {
                        // Shared with `FmodBankSynth::step_shift_recurrence` (`0x14000aa00`):
                        // publishing `gear_idx` ensures rapid shifts follow the exact daemon
                        // debounce recurrence and trigger `gear_int`/`gear_ext` on the accepted block.
                        let cur_gen = self.mailbox.current_generation();
                        self.shared_params
                            .store_gear_with_gen(cur_gen, *new_gear as i32);
                    } else if self.effective_interior_view(self.last_interior_view) {
                        // Retail `RBR!0x004d34a0` (`rbr_dx_transmission_play_gear_change`):
                        // interior camera only, `[CAR::TRANSMISSION]` `GearChange1..3` (`0x004d3320`),
                        // 2D non-attenuated (`DistanceBus::None`, `exterior_origin: false`) on
                        // `SFX_VOL` (`g_effects`) at `0.9f`. Falls back to `dogring` only if
                        // `gear_changes` is empty.
                        let clip_opt = if !self.sfx.gear_changes.is_empty() {
                            let idx = self.next_idx(self.sfx.gear_changes.len());
                            Some(Arc::clone(&self.sfx.gear_changes[idx]))
                        } else if !self.sfx.dogring.is_empty() {
                            let idx = self.next_idx(self.sfx.dogring.len());
                            Some(Arc::clone(&self.sfx.dogring[idx]))
                        } else {
                            None
                        };
                        if let Some(clip) = clip_opt {
                            self.play_stage_one_shot_bus(
                                clip,
                                0.9,
                                1.0,
                                0.0,
                                false,
                                DistanceBus::None,
                            );
                        }
                    }
                }
                StageEvent::TurboBlowOff { intensity } => {
                    let draw = self.next_draw_01();
                    let inten = sanitize_f32(*intensity, 0.0).clamp(0.0, 1.0);
                    // Exact `RBR!0x004acad0..0x004acafc` (`[0x0072f440] = 0.01f`, `R1-A3a-1`):
                    // suppress non-finite / sub-0.01 boost blowoff so `svf_cutoff_hz = 0.0`
                    // never hits the `mixer.rs:1166` `svf_cutoff_hz > 0.0` bypass sentinel.
                    if inten < 0.01 {
                        continue;
                    }
                    if self
                        .fmod_oneshots
                        .as_ref()
                        .is_some_and(FmodOneShotBank::has_blowoff_event)
                    {
                        self.mailbox.push_bounded(AudioCommand::TriggerFmodBlowoff {
                            interior: self.effective_interior_view(self.last_interior_view),
                            intensity: inten,
                            draw,
                        });
                    } else if !self.sfx.bov.is_empty() {
                        let idx = self.next_idx(self.sfx.bov.len());
                        let clip = Arc::clone(&self.sfx.bov[idx]);
                        // Exact `RBR!0x004d3a30..0x004d3d67` (`A3a-O7-3`): constant gain
                        // `SoundDef[0x1062c] * SFX_VOL * AMP::BlowOffValve` (no `0.42 * inten`),
                        // hardcoded `2.0..40.0 m`, and Chamberlin SVF LP with
                        // `cutoff = min(inten, 0.95) * 10025.0 Hz`, `1/Q = 0.945`.
                        let svf_cutoff_hz = inten.min(0.95) * 10_025.0;
                        self.play_stage_one_shot_filtered(
                            clip,
                            self.audio_ini.amp.blow_off_valve,
                            1.0,
                            0.0,
                            false,
                            DistanceBus::BlowOffValve,
                            svf_cutoff_hz,
                        );
                    }
                }
                StageEvent::ExhaustBackfire { intensity } => {
                    let draw = self.next_draw_01();
                    let inten = sanitize_f32(*intensity, 0.0).clamp(0.0, 1.0);
                    if self
                        .fmod_oneshots
                        .as_ref()
                        .is_some_and(FmodOneShotBank::has_backfire_event)
                    {
                        if inten > 0.0 {
                            // Discrete `StageEvent::ExhaustBackfire` already cleared physics/RPM
                            // trigger gating; map positive intensity into NgpFmodDaemon's active
                            // `[0.9, 1.0]` `exhaustpop` band (`NgpFmodDaemon.exe!0x14000b126`,
                            // matching 114/122 `event:/backfire_*` PMLO gates across all 57 banks).
                            let daemon_intensity = (0.9 + 0.1 * inten).clamp(0.9, 1.0);
                            self.mailbox.push_bounded(AudioCommand::TriggerFmodBackfire {
                                interior: self.effective_interior_view(self.last_interior_view),
                                intensity: daemon_intensity,
                                throttle: self.last_throttle,
                                draw,
                            });
                        }
                    } else if inten > 0.0 {
                        // Retail 3-tier `CCarSound::OnEngineNoiseSignal` (`RBR!0x004b06a0`):
                        // 1. Tier 1 (`0x004af280`): `[CAR::EXHAUST]` (`pop1..11`), pitch `0.5*i + 0.75`.
                        if !self.sfx.exhaust_pops.is_empty() {
                            let len = self.sfx.exhaust_pops.len();
                            let idx = if inten > 0.8 && len > 4 {
                                4 + self.next_idx(len - 4)
                            } else {
                                self.next_idx(len)
                            };
                            let clip = Arc::clone(&self.sfx.exhaust_pops[idx]);
                            let gain = self.audio_ini.amp.exhaust_pop.clamp(0.0, 2.0);
                            if gain > 1e-4 {
                                // `A3a-O2-3`: `ExhaustPop` (`0x004af280`) does not call `0x4d4870`.
                                self.play_stage_one_shot_bus(
                                    clip,
                                    gain,
                                    (0.5 * inten + 0.75).clamp(0.75, 1.25),
                                    0.0,
                                    false,
                                    DistanceBus::ExhaustPop,
                                );
                            }
                        }
                        // 2. Tier 2 (`0x004af3f0`): `[CAR::BANGS]` when `intensity > 0.9`
                        //    (or fallback if `[CAR::EXHAUST]` clips are absent).
                        if (inten > 0.9 || self.sfx.exhaust_pops.is_empty())
                            && !self.sfx.bangs.is_empty()
                        {
                            let idx = self.next_idx(self.sfx.bangs.len());
                            let clip = Arc::clone(&self.sfx.bangs[idx]);
                            // `A3a-O2-3`: `ExhaustBang` (`0x004af3f0`) does not call `0x4d4870`.
                            self.play_stage_one_shot_bus(
                                clip,
                                0.95 * inten.clamp(0.3, 1.0) * self.audio_ini.amp.bang,
                                1.0,
                                0.0,
                                false,
                                DistanceBus::ExhaustPop,
                            );
                        }
                        // 3. Tier 3 (`0x004b0940` -> `0x004af180`): 11-event `[CAR%d::EXHAUSTNEW]`
                        //    pop sequencer when `intensity > 0.75`.
                        if inten > 0.75 {
                            let seed = self.next_idx(4) as u8;
                            self.mailbox
                                .push_bounded(AudioCommand::TriggerExhaustPopSequence { seed });
                        }
                    }
                }
                StageEvent::ChassisImpact { intensity } => {
                    self.trigger_impact(*intensity, ImpactAudioKind::HardWall, 0.0);
                }
                StageEvent::SuspensionHit {
                    wheel_idx,
                    intensity,
                } => {
                    self.trigger_suspension_hit_wheel(usize::from(*wheel_idx), *intensity);
                }
                StageEvent::OutsideAssistanceCarReset { .. }
                | StageEvent::SpectatorFlipStart { .. }
                | StageEvent::SpectatorFlipEnd => {}
            }
        }
    }

    /// Full ordered stage audio reset aligned atomically to destination `gear_idx` (on stage
    /// restart, replay seek, or wrap): retires active stage one-shots & co-driver speech, resets
    /// gravel pings, reflection delay lines, rain synth, FMOD shift fluctuation & DSP state, and
    /// telemetry baselines without disturbing UI clicks or menu music.
    pub fn reset_stage_audio_with_gear(&mut self, gear_idx: i32) {
        self.prev_water_depth = 0.0;
        self.prev_broken_props = 0;
        self.prev_windshield_damage = 0.0;
        self.prev_engine_fire = false;
        self.prev_heavy_shatter_impulse = false;
        self.shared_params.set_car_extras(CarAudioExtras::default());
        self.wall_reflection_l = 0.0;
        self.wall_reflection_r = 0.0;
        self.refl_dist_l_m = 5.78;
        self.refl_dist_r_m = 7.82;
        self.has_dls_refl_distances = false;
        self.doppler_ratio = 1.0;
        self.tv_cam_active = false;
        self.heli_level = 0.0;
        self.heli_use_cockpit_clip = false;
        self.dc_ambient_slot = 0;
        self.shared_params.set_dc_ambient_slot(0);
        self.crunch_pulse_frames = 0;
        self.crunch_pulse_amp = 0.0;
        self.last_in_replay = false;
        self.shared_params.set_in_replay(false);
        self.stage_elapsed_s = 0.0;
        self.shared_params.set_stage_elapsed_s(0.0);
        self.mailbox
            .request_stage_reset_with_gear(gear_idx, &self.shared_params);
    }

    /// Full ordered stage audio reset synchronized to a restored [`VehicleState`] (used by Quick
    /// Rewind, Practice Checkpoint recall, and Instant Sector Jump): primes `prev_water_depth` and
    /// `prev_broken_props` from `vehicle` so rewinding into an active splash or broken-prop state
    /// never triggers phantom wood-fence or water-splash SFX on frame 1, while atomically clearing
    /// co-driver speech and aligning engine/gearbox audio to `vehicle.gear_idx`.
    pub fn reset_stage_audio_for_state(&mut self, vehicle: &VehicleState) {
        self.prev_water_depth = (sanitize_f32(vehicle.water_depth_m, 0.0) / 0.45).clamp(0.0, 1.0);
        self.prev_broken_props = vehicle.broken_props_count;
        self.prev_windshield_damage =
            sanitize_f32(vehicle.damage.windshield_damage, 0.0).clamp(0.0, 1.0);
        self.prev_engine_fire = vehicle.damage.engine_fire_triggered;
        self.prev_heavy_shatter_impulse =
            sanitize_f32(vehicle.last_impact_impulse_ns, 0.0) > 5000.0;
        self.shared_params.set_car_extras(CarAudioExtras::default());
        self.wall_reflection_l = 0.0;
        self.wall_reflection_r = 0.0;
        self.refl_dist_l_m = 5.78;
        self.refl_dist_r_m = 7.82;
        self.has_dls_refl_distances = false;
        self.doppler_ratio = 1.0;
        self.tv_cam_active = false;
        self.heli_level = 0.0;
        self.heli_use_cockpit_clip = false;
        self.dc_ambient_slot = 0;
        self.shared_params.set_dc_ambient_slot(0);
        self.crunch_pulse_frames = 0;
        self.crunch_pulse_amp = 0.0;
        self.last_in_replay = false;
        self.shared_params.set_in_replay(false);
        self.stage_elapsed_s = 0.0;
        self.shared_params.set_stage_elapsed_s(0.0);
        self.mailbox
            .request_stage_reset_with_gear(vehicle.gear_idx as i32, &self.shared_params);
    }

    /// Full ordered stage audio reset preserving the currently published `gear_idx`.
    pub fn reset_stage_audio(&mut self) {
        let cur_gear = self.shared_params.load_gear();
        self.reset_stage_audio_with_gear(cur_gear);
    }

    /// Clears queued and in-flight co-driver pacenote speech without resetting engine, ambience,
    /// or UI SFX (e.g. mid-stage voice pack / pacenote style / profile switch).
    pub fn clear_codriver_queue(&mut self) {
        self.mailbox.clear_codriver_queue();
    }

    /// Auditions a sequence of co-driver `.ogg`/`.wav` clips on the dedicated UI preview bus
    /// (plays cleanly even while `vehicle_paused == true` without disturbing frozen stage speech
    /// or ducking music). Returns the number of clips queued (0 when muted or empty).
    pub fn audition_codriver_clips(&mut self, clips: &[PathBuf]) -> usize {
        if self.muted {
            return 0;
        }
        self.clear_codriver_preview();
        let mut count = 0usize;
        for path in clips.iter().take(MAX_CODRIVER_PREVIEW_QUEUE) {
            if let Some(clip) = self.load_or_cache_codriver(path) {
                self.mailbox
                    .push_bounded(AudioCommand::EnqueueCodriverPreviewClip(clip));
                count += 1;
            }
        }
        count
    }

    /// Stops and clears any active or queued Pacenote Editor audition clips without affecting
    /// frozen stage co-driver speech.
    pub fn clear_codriver_preview(&mut self) {
        self.mailbox.clear_codriver_preview_queue();
    }

    /// Plays a Rally School lesson intro briefing voiceover (`rbr_sse_non4gb:0x004b8160` +
    /// `0x004b8200` `kind = 1`) on the UI speech bus (`codriver_preview_queue`) so it stays audible
    /// on briefing screen `0x29` while world/vehicle audio is paused (`0x00567590`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004b8160, rbr_sse_non4gb:0x004b8200, rbr_sse_non4gb:0x00567590
    pub fn play_school_intro_voiceover(&mut self, game_root: &Path, lesson_idx: usize) -> bool {
        if self.muted {
            return false;
        }
        let Some(&clip_id) = SCHOOL_INTRO_VOICEOVER_CLIPS.get(lesson_idx) else {
            return false;
        };
        let Some(clip) = self.load_or_cache_school_clip(game_root, clip_id) else {
            return false;
        };
        self.mailbox.clear_codriver_preview_queue();
        self.mailbox
            .push_bounded(AudioCommand::EnqueueCodriverPreviewClip(clip));
        true
    }

    /// Plays a distance-triggered Rally School DLS instructor cue (`rbr_sse_non4gb:0x004b80c0`,
    /// `0x004992a0`) on the stage speech bus (`codriver_queue`, priority `Damage = 1`), flushing
    /// prior queued cues before enqueuing `clip_ids` so it ducks world audio and automatically
    /// pauses in-place when Escape pause opens (`0x00567590`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004b80c0, rbr_sse_non4gb:0x004992a0, rbr_sse_non4gb:0x00567590
    pub fn play_school_dls_cue(&mut self, game_root: &Path, clip_ids: &[u32]) -> usize {
        if self.muted || clip_ids.is_empty() {
            return 0;
        }
        let mut count = 0usize;
        for (i, &clip_id) in clip_ids.iter().take(MAX_CODRIVER_PREVIEW_QUEUE).enumerate() {
            if let Some(clip) = self.load_or_cache_school_clip(game_root, clip_id) {
                self.mailbox.push_bounded(AudioCommand::EnqueueSpeechClip {
                    clip,
                    priority: SpeechPriority::Damage,
                    gain: 0.95,
                    purge_queue: i == 0,
                });
                count += 1;
            }
        }
        count
    }

    /// Plays the synchronized Rally School post-exercise instructor comment voiceover
    /// (`rbr_sse_non4gb:0x004b8200` `kind = 4/5/6`, `variant = 0..=3`) on the UI speech bus so
    /// it plays cleanly on post-exercise results screens while vehicle audio is paused.
    ///
    /// Provenance: rbr_sse_non4gb:0x004b8200, rbr_sse_non4gb:0x00542aa0, rbr_sse_non4gb:0x005a2510, rbr_sse_non4gb:0x005a26a0
    pub fn play_school_post_run_voiceover(
        &mut self,
        game_root: &Path,
        grade_0_4: u8,
        variant_0_3: u8,
    ) -> bool {
        if self.muted {
            return false;
        }
        let clip_id = school_post_run_voiceover_clip_id(grade_0_4, variant_0_3);
        let Some(clip) = self.load_or_cache_school_clip(game_root, clip_id) else {
            return false;
        };
        self.mailbox.clear_codriver_preview_queue();
        self.mailbox
            .push_bounded(AudioCommand::EnqueueCodriverPreviewClip(clip));
        true
    }

    /// Retail `SSigSoundRallySchool {0, 0, 0, NULL}` (`0x004b8200`): immediately flushes and
    /// silences both stage and UI Rally School voiceover buses so clips never bleed across
    /// briefing, demo, driving, results, or menu transitions.
    ///
    /// Provenance: rbr_sse_non4gb:0x004b8200, rbr_sse_non4gb:0x005a4e70, rbr_sse_non4gb:0x005a4f20
    pub fn stop_school_voiceover(&mut self) {
        self.mailbox.clear_codriver_queue();
        self.mailbox.clear_codriver_preview_queue();
    }

    /// Loads & caches `Audio/RS/<speech_locale>/<clip_id>.ogg` off the RT thread (loose override
    /// first, then direct byte-range seek into `audio.dat`, falling back to `"Eng"` if absent).
    ///
    /// Provenance: rbr_sse_non4gb:0x004b8030, rbr_sse_non4gb:0x004b80c0
    pub fn load_or_cache_school_clip(
        &mut self,
        game_root: &Path,
        clip_id: u32,
    ) -> Option<Arc<AudioClip>> {
        let loc = self.speech_locale;
        if let Some(cached) = self.school_voice_cache.get(&(loc, clip_id)) {
            return Some(Arc::clone(cached));
        }
        // 1. Loose override `Audio/RS/<Loc>/<id>.ogg`.
        let loose_path = resolve_existing_ci(
            &game_root
                .join("Audio")
                .join("RS")
                .join(loc)
                .join(format!("{clip_id}.ogg")),
        );
        if loose_path.is_file()
            && let Ok(clip) = load_audio_file(&loose_path)
        {
            let arc = Arc::new(clip);
            self.school_voice_cache
                .insert((loc, clip_id), Arc::clone(&arc));
            return Some(arc);
        }
        // 2. Direct byte-range seek into `audio.dat` (trying active locale, then `"Eng"` fallback).
        let span = self
            .school_dat_index
            .get(&(loc, clip_id))
            .or_else(|| self.school_dat_index.get(&("Eng", clip_id)))
            .copied()?;
        let (abs_off, size) = span;
        if size == 0 || size > MAX_COMPRESSED_AUDIO_BYTES {
            return None;
        }
        let mut file = std::fs::File::open(resolve_existing_ci(&game_root.join("audio.dat"))).ok()?;
        file.seek(SeekFrom::Start(abs_off as u64)).ok()?;
        let mut raw = vec![0u8; size];
        file.read_exact(&mut raw).ok()?;
        let clip = decode_audio_bytes(&raw).ok()?;
        let arc = Arc::new(clip);
        if self.school_voice_cache.len() >= 256 {
            self.school_voice_cache.clear();
        }
        self.school_voice_cache
            .insert((loc, clip_id), Arc::clone(&arc));
        Some(arc)
    }

    /// Returns the number of indexed `Audio/RS/<lang>/<id>.ogg` entries discovered in `audio.dat`
    /// for `lang_dir` (e.g. `"Eng"`, `"Czh"`, `"Pol"`).
    #[must_use]
    pub fn indexed_school_voiceover_count(&self, lang_dir: &str) -> usize {
        self.school_dat_index
            .keys()
            .filter(|(l, _)| l.eq_ignore_ascii_case(lang_dir))
            .count()
    }

    /// Smoothly mutes or unmutes the real-time mixer output lock-free.
    pub fn set_muted(&mut self, muted: bool) {
        self.muted = muted;
        self.shared_params
            .set_master_volume(if muted { 0.0 } else { 0.85 });
    }

    /// Updates the 6-channel retail audio mixer sliders & `OSND_INCAR` toggle lock-free
    /// (`RBR!0x005868e0`, `0x004d2740`, `0x004b0de9`).
    pub fn set_mixer_gains(&self, gains: AudioMixerGains) {
        self.shared_params.set_mixer_gains(gains);
    }

    /// Returns the currently active 6-channel retail audio mixer gains & `OSND_INCAR` flag.
    #[must_use]
    pub fn mixer_gains(&self) -> AudioMixerGains {
        self.shared_params.load_mixer_gains()
    }

    /// Renders `stereo_frames` of interleaved stereo `f32` PCM offline (for deterministic tests).
    #[must_use]
    pub fn mix_offline(&self, stereo_frames: usize) -> Vec<f32> {
        let len = stereo_frames
            .checked_mul(2)
            .unwrap_or(0)
            .min(MAX_DECODED_FRAMES.saturating_mul(2));
        let mut buf = vec![0.0f32; len];
        if let Some(m_lock) = &self.headless_mixer
            && let Ok(mut m) = m_lock.lock()
        {
            sync_mixer_inputs(&mut m, &self.shared_params, &self.mailbox);
            if !buf.is_empty() {
                m.mix_interleaved(&mut buf, 2);
            }
        }
        buf
    }

    /// Renders `stereo_frames` directly into a caller-provided interleaved stereo slice (zero-alloc
    /// RT callback measurement helper for tests).
    pub fn mix_offline_into(&self, out: &mut [f32], channels: usize) {
        if let Some(m_lock) = &self.headless_mixer
            && let Ok(mut m) = m_lock.lock()
        {
            sync_mixer_inputs(&mut m, &self.shared_params, &self.mailbox);
            if !out.is_empty() {
                m.mix_interleaved(out, channels);
            }
        }
    }

    fn play_one_shot(&self, clip: Arc<AudioClip>, gain: f32, pitch: f32) {
        self.play_one_shot_on_bus(clip, gain, pitch, 0.0, VoiceBus::Stage);
    }

    fn play_exterior_one_shot_panned_bus(
        &self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        distance_bus: DistanceBus,
    ) {
        self.play_stage_one_shot_bus(clip, gain, pitch, pan, true, distance_bus);
    }

    fn play_stage_one_shot_bus(
        &self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        exterior_origin: bool,
        distance_bus: DistanceBus,
    ) {
        self.play_stage_one_shot_filtered(
            clip,
            gain,
            pitch,
            pan,
            exterior_origin,
            distance_bus,
            0.0,
        );
    }

    #[allow(clippy::too_many_arguments)]
    fn play_stage_one_shot_filtered(
        &self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        exterior_origin: bool,
        distance_bus: DistanceBus,
        svf_cutoff_hz: f32,
    ) {
        self.mailbox.push_bounded(AudioCommand::PlayOneShot {
            clip,
            gain,
            pitch,
            pan,
            bus: VoiceBus::Stage,
            exterior_origin,
            distance_bus,
            svf_cutoff_hz,
        });
    }

    fn play_one_shot_on_bus(
        &self,
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
        bus: VoiceBus,
    ) {
        self.mailbox.push_bounded(AudioCommand::PlayOneShot {
            clip,
            gain,
            pitch,
            pan,
            bus,
            exterior_origin: false,
            distance_bus: DistanceBus::None,
            svf_cutoff_hz: 0.0,
        });
    }

    fn load_or_cache_codriver(&mut self, path: &Path) -> Option<Arc<AudioClip>> {
        if let Some(c) = self.codriver_cache.get(path) {
            return Some(Arc::clone(c));
        }
        let clip = Arc::new(load_audio_file(path).ok()?);
        self.codriver_cache
            .insert(path.to_path_buf(), Arc::clone(&clip));
        Some(clip)
    }

    fn next_idx(&mut self, len: usize) -> usize {
        self.rng_counter = self.rng_counter.wrapping_add(1);
        self.rng_counter % len.max(1)
    }

    fn next_draw_01(&mut self) -> f32 {
        self.rng_counter = self.rng_counter.wrapping_add(1);
        // Deterministic quasi-uniform draw in `[0, 1)` matching `NgpFmodDaemon.exe` `rand() % 100 / 100`.
        let step = (self.rng_counter.wrapping_mul(37) % 100) as f32;
        step / 100.0
    }
}

/// Resolves an off-RT audio asset path case-insensitively on case-sensitive filesystems
/// (Linux ext4/btrfs) while keeping an O(1) fast path when the exact path exists.
fn resolve_existing_ci(path: &Path) -> PathBuf {
    if path.exists() {
        return path.to_path_buf();
    }
    let mut missing_rev: Vec<String> = Vec::new();
    let mut cur = path;
    while !cur.exists() {
        let Some(name) = cur.file_name() else {
            return path.to_path_buf();
        };
        missing_rev.push(name.to_string_lossy().into_owned());
        let Some(parent) = cur.parent() else {
            return path.to_path_buf();
        };
        if parent.as_os_str().is_empty() {
            return path.to_path_buf();
        }
        cur = parent;
    }
    missing_rev.reverse();
    let rel = missing_rev.join("/");
    rbr_formats::vfs::resolve_path_ci(cur, &rel).unwrap_or_else(|| path.to_path_buf())
}

fn load_clip_opt(path: &Path) -> Option<Arc<AudioClip>> {
    let resolved = resolve_existing_ci(path);
    load_audio_file(&resolved).ok().map(Arc::new)
}

fn load_stereo_clip_opt(path: &Path) -> Option<Arc<StereoAudioClip>> {
    let resolved = resolve_existing_ci(path);
    load_audio_file_stereo(&resolved)
        .ok()
        .filter(|c| c.sample_rate > 0 && !c.frames.is_empty())
        .map(Arc::new)
}

fn load_dat_clip(
    dat: Option<(&[u8], &DatArchive)>,
    path_suffix: &str,
) -> Option<Arc<AudioClip>> {
    let (bytes, archive) = dat?;
    let entry = archive.find_by_path_suffix(path_suffix)?;
    let raw = archive.entry_bytes(bytes, entry)?;
    decode_audio_bytes(raw).ok().map(Arc::new)
}

fn load_dat_stereo_clip(
    dat: Option<(&[u8], &DatArchive)>,
    path_suffix: &str,
) -> Option<Arc<StereoAudioClip>> {
    let (bytes, archive) = dat?;
    let entry = archive.find_by_path_suffix(path_suffix)?;
    let raw = archive.entry_bytes(bytes, entry)?;
    decode_audio_bytes_stereo(raw)
        .ok()
        .filter(|c| c.sample_rate > 0 && !c.frames.is_empty())
        .map(Arc::new)
}

fn load_dat_dir_clips(
    dat: Option<(&[u8], &DatArchive)>,
    dir_fragment: &str,
    ext: &str,
    max_clips: usize,
) -> Vec<Arc<AudioClip>> {
    let Some((bytes, archive)) = dat else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for entry in archive.files_in_dir(dir_fragment, ext).into_iter().take(max_clips) {
        if let Some(raw) = archive.entry_bytes(bytes, entry)
            && let Ok(clip) = decode_audio_bytes(raw)
        {
            out.push(Arc::new(clip));
        }
    }
    out
}

fn load_dir_wavs(dir: &Path, max_clips: usize) -> Vec<Arc<AudioClip>> {
    let resolved = resolve_existing_ci(dir);
    let Ok(rd) = std::fs::read_dir(&resolved) else {
        return Vec::new();
    };
    let mut paths: Vec<PathBuf> = rd
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.extension()
                .is_some_and(|e| e.eq_ignore_ascii_case("wav") || e.eq_ignore_ascii_case("ogg"))
        })
        .collect();
    paths.sort();
    let mut out = Vec::new();
    for p in paths.into_iter().take(max_clips) {
        if let Ok(c) = load_audio_file(&p) {
            out.push(Arc::new(c));
        }
    }
    out
}

fn load_music_track_stereo(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    rel_path: &str,
    fallback_suffix: &str,
) -> Option<Arc<StereoAudioClip>> {
    let suffix = rel_path
        .strip_prefix("Audio/")
        .or_else(|| rel_path.strip_prefix("audio/"))
        .unwrap_or(rel_path);
    load_stereo_clip_opt(&game_root.join(rel_path))
        .or_else(|| load_dat_stereo_clip(dat, suffix))
        .or_else(|| load_dat_stereo_clip(dat, fallback_suffix))
}

/// Loads looping environment/water/scrape/rumble/wind/crowd/stereo-music & `IMPACT::GRUS` pools
/// from `Audio/` and `audio.dat`. Pre-loads all distinct `[MUSICPC::REPLAY]` tracks so Replay mode
/// entry reselection (`RBR!0x004b4760`) switches tracks with zero RT allocations or disk I/O.
///
/// Provenance: rbr_sse_non4gb:0x004aae10, rbr_sse_non4gb:0x004b4760, rbr_sse_non4gb:0x004d69a0,
/// rbr_sse_non4gb:0x004d6cb0, rbr_sse_non4gb:0x004d7330
fn load_dat_bytes<'a>(
    dat: Option<(&'a [u8], &'a DatArchive)>,
    path_suffix: &str,
) -> Option<&'a [u8]> {
    let (bytes, archive) = dat?;
    let entry = archive.find_by_path_suffix(path_suffix)?;
    archive.entry_bytes(bytes, entry)
}

fn load_ini_loose_or_dat(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    loose_rel: &str,
    dat_suffix: &str,
) -> Option<IniDoc> {
    if let Ok(bytes) = std::fs::read(resolve_existing_ci(&game_root.join(loose_rel))) {
        return Some(IniDoc::parse_bytes(&bytes));
    }
    load_dat_bytes(dat, dat_suffix).map(IniDoc::parse_bytes)
}

/// Resolves an INI-referenced audio path (e.g. `"Audio/Ambient/Europe/bird01"` or with `.wav`/`.ogg`)
/// loose-first from `game_root` (matching RSF override semantics), falling back to `audio.dat`.
fn load_audio_rel(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    rel: &str,
    default_ext: &str,
) -> Option<Arc<AudioClip>> {
    let clean = rel.trim().replace('\\', "/");
    let has_ext = clean.to_ascii_lowercase().ends_with(".wav")
        || clean.to_ascii_lowercase().ends_with(".ogg");
    let full = if has_ext {
        clean
    } else {
        format!("{clean}.{default_ext}")
    };
    if let Some(c) = load_clip_opt(&game_root.join(&full)) {
        return Some(c);
    }
    let suffix = full
        .strip_prefix("Audio/")
        .or_else(|| full.strip_prefix("audio/"))
        .unwrap_or(&full)
        .to_ascii_lowercase();
    load_dat_clip(dat, &suffix)
}

/// Loads a WAV clip loose-first over `audio.dat` while also extracting optional RIFF `smpl`
/// loop points (`heli_g.wav` `0..62975`, `heli_r.wav` `0..59004`).
fn load_wav_with_loop(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    loose_rel: &str,
    dat_suffix: &str,
) -> (Option<Arc<AudioClip>>, Option<(u32, u32)>) {
    if let Ok(raw) = std::fs::read(resolve_existing_ci(&game_root.join(loose_rel)))
        && let Ok(clip) = decode_audio_bytes(&raw)
    {
        let lp = decode_wav_loop_points(&raw);
        return (Some(Arc::new(clip)), lp);
    }
    if let Some(raw) = load_dat_bytes(dat, dat_suffix)
        && let Ok(clip) = decode_audio_bytes(raw)
    {
        let lp = decode_wav_loop_points(raw);
        return (Some(Arc::new(clip)), lp);
    }
    (None, None)
}

fn load_localized_speech_clips(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    loc: &str,
) -> ([Option<Arc<AudioClip>>; 8], Option<Arc<AudioClip>>) {
    let loc_lower = loc.to_ascii_lowercase();
    let damage_speech = std::array::from_fn(|i| {
        let stem = DamageSpeechKind::ALL[i].clip_stem();
        load_clip_opt(&game_root.join(format!("Audio/Speech/Broken/{loc}/{stem}.ogg")))
            .or_else(|| load_dat_clip(dat, &format!("speech/broken/{loc_lower}/{stem}.ogg")))
            .or_else(|| {
                (loc != "Eng").then(|| {
                    load_clip_opt(&game_root.join(format!("Audio/Speech/Broken/Eng/{stem}.ogg")))
                        .or_else(|| load_dat_clip(dat, &format!("speech/broken/eng/{stem}.ogg")))
                })?
            })
    });
    let incident_chopper =
        load_clip_opt(&game_root.join(format!("Audio/RallyIncident/{loc}/snd_chopper.wav")))
            .or_else(|| {
                load_clip_opt(
                    &game_root.join(format!("Audio/Speech/RallyIncident/{loc}/snd_chopper.wav")),
                )
            })
            .or_else(|| {
                load_dat_clip(
                    dat,
                    &format!("speech/rallyincident/{loc_lower}/snd_chopper.wav"),
                )
            })
            .or_else(|| {
                (loc != "Eng").then(|| {
                    load_clip_opt(&game_root.join("Audio/RallyIncident/Eng/snd_chopper.wav"))
                        .or_else(|| load_dat_clip(dat, "speech/rallyincident/eng/snd_chopper.wav"))
                })?
            });
    (damage_speech, incident_chopper)
}

/// Deterministic fallback metallic gear-tooth grinding loop (`44_100 Hz`, `0.5 s`) used only
/// when `Plugins/RBRControls/Shifter_Error.wav(.sample)` is absent.
fn synth_gear_grind_loop() -> AudioClip {
    let sr = 44_100u32;
    let n = (sr / 2) as usize;
    let mut samples = Vec::with_capacity(n);
    let mut rng: u32 = 0x5EED_6EA2;
    for i in 0..n {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        let noise = ((rng & 0xFFFF) as f32 / 32_768.0) - 1.0;
        let t = i as f32 / sr as f32;
        // Modulated gear-tooth chatter around 190 Hz + metallic harmonics at 820 / 1680 Hz.
        let chatter = 0.5 + 0.5 * (t * 190.0 * std::f32::consts::TAU).sin();
        let metal = 0.45 * (t * 820.0 * std::f32::consts::TAU).sin()
            + 0.30 * (t * 1680.0 * std::f32::consts::TAU).sin()
            + 0.25 * noise;
        samples.push((metal * chatter * 0.55).clamp(-0.95, 0.95));
    }
    AudioClip {
        sample_rate: sr,
        samples,
    }
}

fn load_stereo_clip_and_meta(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    rel_path: &str,
) -> Option<(Arc<StereoAudioClip>, OggTrackMetadata)> {
    if let Ok(raw) = std::fs::read(resolve_existing_ci(&game_root.join(rel_path)))
        && let Ok(clip) = decode_audio_bytes_stereo(&raw)
        && clip.sample_rate > 0
        && !clip.frames.is_empty()
    {
        let meta = extract_ogg_track_metadata(&raw);
        return Some((Arc::new(clip), meta));
    }
    let suffix = rel_path
        .strip_prefix("Audio/")
        .or_else(|| rel_path.strip_prefix("audio/"))
        .unwrap_or(rel_path);
    if let Some(raw) = load_dat_bytes(dat, suffix)
        && let Ok(clip) = decode_audio_bytes_stereo(raw)
        && clip.sample_rate > 0
        && !clip.frames.is_empty()
    {
        let meta = extract_ogg_track_metadata(raw);
        return Some((Arc::new(clip), meta));
    }
    None
}

fn load_ambient_clips(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    car_slot: Option<usize>,
) -> (
    AmbientAudioClips,
    SoundMusicConfig,
    Vec<String>,
    Vec<OggTrackMetadata>,
) {
    let ambient_ini = load_ini_loose_or_dat(
        game_root,
        dat,
        "Audio/Ambient/europe.ini",
        "ambient/europe.ini",
    )
    .map(|d| AmbientFxIni::from_ini(&d))
    .unwrap_or_default();
    let service_ini = load_ini_loose_or_dat(game_root, dat, "Audio/Service.ini", "audio/service.ini")
        .map(|d| ServiceSfxIni::from_ini(&d))
        .unwrap_or_default();

    // Retail `CTireSnd` (`RBR!0x004d69a0`, `A3a-O4-8`) loads ONLY `[TIRE::SURFACES] SkidWater`;
    // `RichardBurnsRally_SSE.exe` has 0 references to `normwater.wav`.
    let water_skid = load_clip_opt(&game_root.join("Audio/Surfaces/Skid/skidwater.wav"))
        .or_else(|| load_dat_clip(dat, "surfaces/skid/skidwater.wav"));
    let wall_scrape = load_clip_opt(&game_root.join("Audio/Impact/Addon/skrynkel.wav"))
        .or_else(|| load_dat_clip(dat, "impact/addon/skrynkel.wav"));
    let gear_grind = load_clip_opt(&game_root.join("Plugins/RBRControls/Shifter_Error.wav"))
        .or_else(|| load_clip_opt(&game_root.join("Plugins/RBRControls/Shifter_Error.wav.sample")))
        .or_else(|| Some(Arc::new(synth_gear_grind_loop())));
    let rumble = load_clip_opt(&game_root.join("Audio/Cars/Effects/Rumble.wav"))
        .or_else(|| load_dat_clip(dat, "cars/effects/rumble.wav"));
    let wind = ambient_ini
        .wind
        .as_deref()
        .and_then(|p| load_audio_rel(game_root, dat, p, "wav"))
        .or_else(|| load_clip_opt(&game_root.join("Audio/Ambient/wind.wav")))
        .or_else(|| load_dat_clip(dat, "ambient/wind.wav"));
    // Retail `RichardBurnsRally_SSE.exe` has 0 references to `ambient/crowd.wav` (`A3a-O3-9`;
    // only `DirectorsCut.dll` plays its own `crowd1.wav` ambient loop).
    let crowd = None;

    // Ambient forest birds (`Audio/Ambient/europe.ini`, loose RSF overrides `audio.dat`!).
    let mut birds = Vec::new();
    for p in &ambient_ini.birds {
        if let Some(c) = load_audio_rel(game_root, dat, p, "wav") {
            birds.push(c);
        }
    }
    if birds.is_empty() {
        for name in ["bird01", "bird02", "bird03", "bird04", "bird05", "bird06", "crow"] {
            if let Some(c) =
                load_audio_rel(game_root, dat, &format!("Audio/Ambient/Europe/{name}"), "wav")
            {
                birds.push(c);
            }
        }
    }

    // Helicopter rotor loops (`heli_r.wav` cockpit/in-stage, `heli_g.wav` exterior) with `smpl` loops.
    let (heli_interior, heli_interior_loop) =
        load_wav_with_loop(game_root, dat, "Audio/Ambient/heli_r.wav", "ambient/heli_r.wav");
    let (heli_exterior, heli_exterior_loop) =
        load_wav_with_loop(game_root, dat, "Audio/Ambient/heli_g.wav", "ambient/heli_g.wav");

    // Service Park garage bed + 3D workshop tool FX (`Audio/Service.ini`, `RBR!0x004b9410`).
    let service_bg = service_ini
        .background
        .as_deref()
        .and_then(|p| load_audio_rel(game_root, dat, p, "wav"))
        .or_else(|| load_audio_rel(game_root, dat, "Audio/Service/bg", "wav"));
    let mut service_fx = Vec::new();
    for p in &service_ini.workshop_fx {
        if let Some(c) = load_audio_rel(game_root, dat, p, "wav") {
            service_fx.push(c);
        }
    }
    if service_fx.is_empty() {
        for name in ["pneu", "badaboom", "medium", "soft", "flerp"] {
            if let Some(c) =
                load_audio_rel(game_root, dat, &format!("Audio/Service/{name}"), "wav")
            {
                service_fx.push(c);
            }
        }
    }

    let mut music_cfg = SoundMusicConfig::load_from_game_root(game_root);

    let music_frontend_stereo = load_music_track_stereo(
        game_root,
        dat,
        &music_cfg.frontend_track,
        "music/ba.ogg",
    );
    let music_service_park_stereo = load_music_track_stereo(
        game_root,
        dat,
        &music_cfg.service_park_track,
        "music/sp.ogg",
    );
    let mut replay_track_paths: Vec<String> = Vec::new();
    let mut replay_track_metadata: Vec<OggTrackMetadata> = Vec::new();
    let mut music_replay_tracks: Vec<Arc<StereoAudioClip>> = Vec::new();
    for path in music_cfg
        .replay_numbered_tracks
        .iter()
        .map(|(_, p)| p)
        .chain(music_cfg.replay_tracks.iter())
    {
        if replay_track_paths
            .iter()
            .any(|existing| existing.eq_ignore_ascii_case(path))
        {
            continue;
        }
        // Load strictly the configured playable non-empty track so empty/missing tracks never
        // shift replay voice indices relative to `replay_track_paths`.
        if let Some((clip, meta)) = load_stereo_clip_and_meta(game_root, dat, path) {
            replay_track_paths.push(path.clone());
            replay_track_metadata.push(meta);
            music_replay_tracks.push(clip);
        }
    }
    if music_replay_tracks.is_empty()
        && let Some((cy, meta)) = load_stereo_clip_and_meta(game_root, dat, "Audio/Music/cy.ogg")
    {
        replay_track_paths.push("Audio/Music/cy.ogg".to_string());
        replay_track_metadata.push(meta);
        music_replay_tracks.push(cy);
    }
    if music_replay_tracks.is_empty()
        && let Some(fe) = music_frontend_stereo.clone()
    {
        let fe_meta = load_stereo_clip_and_meta(game_root, dat, &music_cfg.frontend_track)
            .map(|(_, m)| m)
            .unwrap_or_default();
        replay_track_paths.push(music_cfg.frontend_track.clone());
        replay_track_metadata.push(fe_meta);
        music_replay_tracks.push(fe);
    }
    // Always prune unplayable/empty entries from `music_cfg` (even when zero playable tracks exist)
    // so `select_replay_track` never reports an unplayable track and always maps 1-to-1 into
    // `music_replay_tracks`.
    music_cfg
        .replay_numbered_tracks
        .retain(|(_, p)| replay_track_paths.iter().any(|ok| ok.eq_ignore_ascii_case(p)));
    music_cfg
        .replay_tracks
        .retain(|p| replay_track_paths.iter().any(|ok| ok.eq_ignore_ascii_case(p)));
    if !replay_track_paths.is_empty()
        && music_cfg.replay_tracks.is_empty()
        && music_cfg.replay_numbered_tracks.is_empty()
    {
        music_cfg.replay_tracks = replay_track_paths.clone();
    }
    let music_replay_stereo = music_replay_tracks.first().cloned();

    // `A3a-O1-5`: Loose VFS priority before `audio.dat`, preserving all 21 `[IMPACT::GRUS]` `Snd0..Snd20` clips.
    let mut gravel_pings = load_dir_wavs(&game_root.join("Audio/Impact/Grus"), 21);
    if gravel_pings.is_empty() {
        gravel_pings = load_dat_dir_clips(dat, "impact/grus", ".wav", 21);
    }

    // Retail `RBR!0x004ace10` (all 7 `Audio/Impact/Offroad/01..07.wav` clips) &
    // `RBR!0x004ad090` (`[CAR::IGNITION]` `Audio/Cars/Effects/ignition.wav`).
    let effects_ini = load_ini_loose_or_dat(
        game_root,
        dat,
        "Audio/Cars/Effects.ini",
        "cars/effects.ini",
    )
    .map(|d| CarEffectsIni::from_ini(&d))
    .unwrap_or_default();
    let mut offroad_brush: Vec<Arc<AudioClip>> = effects_ini
        .offroad
        .iter()
        .take(7)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if offroad_brush.is_empty() {
        offroad_brush = load_dir_wavs(&game_root.join("Audio/Impact/Offroad"), 7);
    }
    if offroad_brush.is_empty() {
        offroad_brush = load_dat_dir_clips(dat, "impact/offroad", ".wav", 7);
    }
    let ignition_starter = effects_ini
        .ignition
        .iter()
        .find_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .or_else(|| load_clip_opt(&game_root.join("Audio/Cars/Effects/ignition.wav")))
        .or_else(|| load_dat_clip(dat, "cars/effects/ignition.wav"));

    // Retail `RBR!0x004ad2b0`: `[CAR::EFFECTS]` `Effect2` (`Audio/Cars/Effects/cooler.wav`).
    let cooler_steam = effects_ini
        .effects
        .get(1)
        .and_then(|p| load_audio_rel(game_root, dat, p, "wav"))
        .or_else(|| load_clip_opt(&game_root.join("Audio/Cars/Effects/cooler.wav")))
        .or_else(|| load_dat_clip(dat, "cars/effects/cooler.wav"));

    // Retail `RBR!0x004d7590`: `[CAR::DRIVESHAFT]` `DS1..13` (`Audio/Cars/Effects/DriveShaft/1..13.wav`).
    let mut driveshaft_clicks: Vec<Arc<AudioClip>> = effects_ini
        .driveshaft
        .iter()
        .take(13)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if driveshaft_clicks.is_empty() {
        driveshaft_clicks = load_dir_wavs(&game_root.join("Audio/Cars/Effects/DriveShaft"), 13);
    }
    if driveshaft_clicks.is_empty() {
        driveshaft_clicks = load_dat_dir_clips(dat, "cars/effects/driveshaft", ".wav", 13);
    }

    // Retail `RBR!0x004d3510`: all 8 `[CAR::DOGRINGS]` `DR1..8` (`Audio/Cars/Effects/Dogring/1..8.wav`).
    let mut dogring_rattle: Vec<Arc<AudioClip>> = effects_ini
        .dogrings
        .iter()
        .take(8)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if dogring_rattle.is_empty() {
        dogring_rattle = load_dir_wavs(&game_root.join("Audio/Cars/Effects/Dogring"), 8);
    }
    if dogring_rattle.is_empty() {
        dogring_rattle = load_dat_dir_clips(dat, "cars/effects/dogring", ".wav", 8);
    }

    // Retail `RBR!0x004b1560`: `[CAR%d::EXHAUSTNEW]` `Pop1..11` (`Audio/Cars/Effects/PopsNew/1..11.wav`).
    let slot_idx = car_slot.unwrap_or(0).min(7);
    let slot_exhaust_new = if effects_ini.exhaust_pops_new_by_car[slot_idx].is_empty() {
        &effects_ini.exhaust_pops_new
    } else {
        &effects_ini.exhaust_pops_new_by_car[slot_idx]
    };
    let mut exhaust_pops_new: Vec<Arc<AudioClip>> = slot_exhaust_new
        .iter()
        .take(11)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if exhaust_pops_new.is_empty() {
        exhaust_pops_new = load_dir_wavs(&game_root.join("Audio/Cars/Effects/PopsNew"), 11);
    }
    if exhaust_pops_new.is_empty() {
        exhaust_pops_new = load_dat_dir_clips(dat, "cars/effects/popsnew", ".wav", 11);
    }

    (
        AmbientAudioClips {
            water_skid,
            wall_scrape,
            gear_grind,
            wind,
            crowd,
            gravel_pings,
            rumble,
            birds,
            offroad_brush,
            ignition_starter,
            heli_interior,
            heli_interior_loop,
            heli_exterior,
            heli_exterior_loop,
            service_bg,
            service_fx,
            music_frontend: None,
            music_service_park: None,
            music_replay: None,
            music_frontend_stereo,
            music_service_park_stereo,
            music_replay_stereo,
            music_replay_tracks,
            cooler_steam,
            driveshaft_clicks,
            dogring_rattle,
            exhaust_pops_new,
        },
        music_cfg,
        replay_track_paths,
        replay_track_metadata,
    )
}

/// Loads shipped `Plugins/DirectorsCut/data/sounds/{heli1,heli2,crowd1}.wav` (`0x10086b30`,
/// `A3a-O1-2`) in native stereo for zero-allocation full-file looping playback in `MixerState`.
fn load_dc_ambient_clips(game_root: &Path) -> [Option<Arc<StereoAudioClip>>; 3] {
    const NAMES: [&str; 3] = ["heli1.wav", "heli2.wav", "crowd1.wav"];
    let Some(dir) = rbr_formats::vfs::resolve_path_ci(game_root, "Plugins/DirectorsCut/data/sounds")
    else {
        return [None, None, None];
    };
    NAMES.map(|name| {
        let p = rbr_formats::vfs::resolve_path_ci(&dir, name)?;
        let bytes = std::fs::read(&p).ok()?;
        let clip = decoder::decode_wav_stereo(&bytes).ok()?;
        Some(Arc::new(clip))
    })
}

fn load_sound_effect_bank(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    sample_rate: u32,
    speech_locale: &str,
) -> SoundEffectBank {
    let effects_ini = load_ini_loose_or_dat(
        game_root,
        dat,
        "Audio/Cars/Effects.ini",
        "cars/effects.ini",
    )
    .map(|d| CarEffectsIni::from_ini(&d))
    .unwrap_or_default();
    let impact_ini =
        load_ini_loose_or_dat(game_root, dat, "Audio/Impact/Sound.ini", "impact/sound.ini")
            .map(|d| ImpactSoundIni::from_ini(&d))
            .unwrap_or_default();

    // `A3a-O1-5`: Loose `Audio/Game/*.wav` first, falling back to packed `audio.dat` (`game/*.wav`).
    let countdown = [
        load_clip_opt(&game_root.join("Audio/Game/Go.wav"))
            .or_else(|| load_dat_clip(dat, "game/go.wav")),
        load_clip_opt(&game_root.join("Audio/Game/One.wav"))
            .or_else(|| load_dat_clip(dat, "game/one.wav")),
        load_clip_opt(&game_root.join("Audio/Game/Two.wav"))
            .or_else(|| load_dat_clip(dat, "game/two.wav")),
        load_clip_opt(&game_root.join("Audio/Game/Three.wav"))
            .or_else(|| load_dat_clip(dat, "game/three.wav")),
    ];
    let countdown_fallback = [
        Arc::new(AudioClip::synth_chime(sample_rate, &[880.0], 0.28)),
        Arc::new(AudioClip::synth_chime(sample_rate, &[440.0], 0.28)),
        Arc::new(AudioClip::synth_chime(sample_rate, &[440.0], 0.28)),
        Arc::new(AudioClip::synth_chime(sample_rate, &[440.0], 0.28)),
    ];
    let mut dogring: Vec<Arc<AudioClip>> = effects_ini
        .dogrings
        .iter()
        .take(8)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if dogring.is_empty() {
        dogring = load_dir_wavs(&game_root.join("Audio/Cars/Effects/Dogring"), 8);
    }
    if dogring.is_empty() {
        dogring = load_dat_dir_clips(dat, "cars/effects/dogring", ".wav", 8);
    }
    let gear_changes: Vec<Arc<AudioClip>> = effects_ini
        .gear_changes
        .iter()
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();

    let mut bov = Vec::new();
    // Exact `RBR!0x004d3b30..0x004d3bba` (`A3a-O2-5`): loads `[CAR::OTHER] Valve` (`BlowOffValve.wav`)
    // exclusively (`BlowOffValve2.wav` has 0 references in `RichardBurnsRally_SSE.exe` and `NGP.dll`).
    if let Some(p) = &effects_ini.blow_off_valve
        && let Some(c) = load_audio_rel(game_root, dat, p, "wav")
    {
        bov.push(c);
    }
    if bov.is_empty()
        && let Some(c) = load_audio_rel(game_root, dat, "Audio/Cars/Effects/BlowOffValve", "wav")
    {
        bov.push(c);
    }
    if bov.is_empty() {
        bov = load_dir_wavs(&game_root.join("Audio/Cars/Effects/Blowoff"), 4);
    }
    let mut bangs: Vec<Arc<AudioClip>> = effects_ini
        .bangs
        .iter()
        .take(6)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if bangs.is_empty() {
        bangs = load_dir_wavs(&game_root.join("Audio/Cars/Effects/Bang"), 6);
    }
    if bangs.is_empty() {
        bangs = load_dat_dir_clips(dat, "cars/effects/bang", ".wav", 6);
    }
    if bangs.is_empty() {
        bangs = load_dir_wavs(&game_root.join("Audio/Cars/Effects/PopsNew"), 6);
    }
    // Retail `RBR!0x004b16c0` -> `0x004af280`: `[CAR::EXHAUST]` `Pop1..11` (`pop1..11.wav`).
    let mut exhaust_pops: Vec<Arc<AudioClip>> = effects_ini
        .exhaust_pops
        .iter()
        .take(11)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if exhaust_pops.is_empty() {
        for idx in 1..=11u32 {
            if let Some(c) =
                load_audio_rel(game_root, dat, &format!("Audio/Cars/Effects/pop{idx}"), "wav")
            {
                exhaust_pops.push(c);
            }
        }
    }
    // Retail `RBR!0x004ac2c0` -> `0x004d7700`: `[CAR::SQUEEKS]` `Sqe1..18` (`SuspSqee/01..18.wav`).
    let mut squeeks: Vec<Arc<AudioClip>> = effects_ini
        .squeeks
        .iter()
        .take(18)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if squeeks.is_empty() {
        squeeks = load_dir_wavs(&game_root.join("Audio/Cars/Effects/SuspSqee"), 18);
    }
    if squeeks.is_empty() {
        squeeks = load_dat_dir_clips(dat, "cars/effects/suspsqee", ".wav", 18);
    }
    // Retail `RBR!0x004ad1c0`: `[CAR::EFFECTS]` `Effect1` (`Audio/Cars/Effects/Fire.wav`, one-shot).
    let engine_fire = effects_ini
        .effects
        .first()
        .and_then(|p| load_audio_rel(game_root, dat, p, "wav"))
        .or_else(|| load_clip_opt(&game_root.join("Audio/Cars/Effects/Fire.wav")))
        .or_else(|| load_dat_clip(dat, "cars/effects/fire.wav"));
    let suspension_hits: Vec<Arc<AudioClip>> = effects_ini
        .suspension
        .iter()
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();

    // Retail `[IMPACT::RANGED]` (`01..20`, `RBR!0x004b2ed0`): 20 severity-graded impact clips.
    let mut impacts_ranged: Vec<Arc<AudioClip>> = impact_ini
        .ranged
        .iter()
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impacts_ranged.is_empty() {
        impacts_ranged = load_dir_wavs(&game_root.join("Audio/Impact/Ranged"), 20);
    }
    if impacts_ranged.is_empty() {
        impacts_ranged = load_dat_dir_clips(dat, "impact/ranged", ".wav", 20);
    }

    // Retail `Audio/Impact/Sound.ini` uses Heavy/Medium (hard), Branch (wood), SoftMet (panel),
    // and Soft/Offroad (soft bank/bush) rather than nonexistent Hard/Metal/Bush folders.
    let mut impacts_hard: Vec<Arc<AudioClip>> = impact_ini
        .heavy
        .iter()
        .take(6)
        .chain(impact_ini.medium.iter().take(4))
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impacts_hard.is_empty() {
        impacts_hard = load_dir_wavs(&game_root.join("Audio/Impact/Heavy"), 6);
        if impacts_hard.is_empty() {
            impacts_hard = load_dat_dir_clips(dat, "impact/heavy", ".wav", 6);
        }
        let mut impacts_med = load_dir_wavs(&game_root.join("Audio/Impact/Medium"), 4);
        if impacts_med.is_empty() {
            impacts_med = load_dat_dir_clips(dat, "impact/medium", ".wav", 4);
        }
        impacts_hard.extend(impacts_med);
    }
    if impacts_hard.is_empty() {
        impacts_hard = load_dir_wavs(&game_root.join("Audio/Impact/Hard"), 8);
    }

    let mut impacts_wood: Vec<Arc<AudioClip>> = impact_ini
        .branch
        .iter()
        .take(6)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impacts_wood.is_empty() {
        impacts_wood = load_dir_wavs(&game_root.join("Audio/Impact/Branch"), 6);
    }
    if impacts_wood.is_empty() {
        impacts_wood = load_dat_dir_clips(dat, "impact/branch", ".wav", 6);
    }

    let mut impacts_panel: Vec<Arc<AudioClip>> = impact_ini
        .softmet
        .iter()
        .take(6)
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impacts_panel.is_empty() {
        impacts_panel = load_dir_wavs(&game_root.join("Audio/Impact/SoftMet"), 6);
    }
    if impacts_panel.is_empty() {
        impacts_panel = load_dat_dir_clips(dat, "impact/softmet", ".wav", 6);
    }
    if impacts_panel.is_empty() {
        impacts_panel = load_dat_dir_clips(dat, "impact/addon", ".wav", 6);
    }

    let mut impacts_soft: Vec<Arc<AudioClip>> = impact_ini
        .soft
        .iter()
        .take(6)
        .chain(effects_ini.offroad.iter().take(7))
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impacts_soft.is_empty() {
        impacts_soft = load_dir_wavs(&game_root.join("Audio/Impact/Soft"), 6);
        if impacts_soft.is_empty() {
            impacts_soft = load_dat_dir_clips(dat, "impact/soft", ".wav", 6);
        }
        let mut impacts_offroad = load_dir_wavs(&game_root.join("Audio/Impact/Offroad"), 7);
        if impacts_offroad.is_empty() {
            impacts_offroad = load_dat_dir_clips(dat, "impact/offroad", ".wav", 7);
        }
        impacts_soft.extend(impacts_offroad);
    }
    if impacts_soft.is_empty() {
        impacts_soft = load_dir_wavs(&game_root.join("Audio/Impact/Bush"), 6);
    }

    // Retail `[IMPACT::GLASS]` (`RBR!0x004b2d10`) & `[IMPACT::SHATTER]` (`RBR!0x004b2df0`).
    let mut impacts_glass: Vec<Arc<AudioClip>> = impact_ini
        .glass
        .iter()
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impacts_glass.is_empty() {
        impacts_glass = load_dir_wavs(&game_root.join("Audio/Impact/Glass"), 4);
    }
    if impacts_glass.is_empty() {
        impacts_glass = load_dat_dir_clips(dat, "impact/glass", ".wav", 4);
    }
    let mut impacts_shatter: Vec<Arc<AudioClip>> = impact_ini
        .shatter
        .iter()
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impacts_shatter.is_empty() {
        impacts_shatter = load_dir_wavs(&game_root.join("Audio/Impact/Shatter"), 12);
    }
    if impacts_shatter.is_empty() {
        impacts_shatter = load_dat_dir_clips(dat, "impact/shatter", ".wav", 12);
    }

    // Retail `[IMPACT::VARIOUS]` (`Audio/Impact/Glass/birdhit.wav`, `RBR!0x004b2460`).
    let mut impacts_birdstrike: Vec<Arc<AudioClip>> = impact_ini
        .various
        .iter()
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impacts_birdstrike.is_empty()
        && let Some(c) = load_clip_opt(&game_root.join("Audio/Impact/Glass/birdhit.wav"))
            .or_else(|| load_dat_clip(dat, "impact/glass/birdhit.wav"))
    {
        impacts_birdstrike.push(c);
    }

    // Localized damage speech (`Audio/Speech/Broken/<Loc>/*`) & spectator chopper (`snd_chopper.wav`).
    let (damage_speech, incident_chopper) =
        load_localized_speech_clips(game_root, dat, speech_locale);

    // Incident speech (`sendheli.ogg`, `w_way1.ogg`, `w_way2.ogg`).
    let incident_sendheli = load_clip_opt(&game_root.join("Audio/Incident/sendheli.ogg"))
        .or_else(|| load_dat_clip(dat, "speech/incident/sendheli.ogg"));
    let mut incident_wrong_way = Vec::new();
    for stem in ["w_way1.ogg", "w_way2.ogg"] {
        if let Some(c) = load_clip_opt(&game_root.join(format!("Audio/Incident/{stem}")))
            .or_else(|| load_dat_clip(dat, &format!("speech/incident/{stem}")))
        {
            incident_wrong_way.push(c);
        }
    }

    // Heavy impact vocal reactions (`[IMPACT::SPEECH]` -> `ugh.wav`, `ughhard.wav`).
    let mut impact_speech: Vec<Arc<AudioClip>> = impact_ini
        .speech
        .iter()
        .filter_map(|p| load_audio_rel(game_root, dat, p, "wav"))
        .collect();
    if impact_speech.is_empty() {
        for stem in ["ugh.wav", "ughhard.wav"] {
            if let Some(c) =
                load_clip_opt(&game_root.join(format!("Audio/Speech/Impact/Speech/{stem}")))
                    .or_else(|| load_clip_opt(&game_root.join(format!("Audio/Impact/Speech/{stem}"))))
                    .or_else(|| load_dat_clip(dat, &format!("impact/speech/{stem}")))
            {
                impact_speech.push(c);
            }
        }
    }

    // Trackside spectator siren (`Audio/Ambient/siren.wav`, `RBR!0x004d5d00`).
    let siren = load_clip_opt(&game_root.join("Audio/Ambient/siren.wav"))
        .or_else(|| load_dat_clip(dat, "ambient/siren.wav"));

    let wiper_up = effects_ini
        .wiper_up
        .as_deref()
        .and_then(|p| load_audio_rel(game_root, dat, p, "wav"))
        .or_else(|| load_dat_clip(dat, "cars/effects/wiperup.wav"));
    let wiper_down = effects_ini
        .wiper_down
        .as_deref()
        .and_then(|p| load_audio_rel(game_root, dat, p, "wav"))
        .or_else(|| load_dat_clip(dat, "cars/effects/wiperdwn.wav"));
    let wiper_eng = effects_ini
        .wiper_engine
        .as_deref()
        .and_then(|p| load_audio_rel(game_root, dat, p, "wav"))
        .or_else(|| load_dat_clip(dat, "cars/effects/wipereng.wav"));

    // Retail frontend UI navigation SFX (`Audio/Frontend/*.wav`).
    let ui_cursor_up = load_clip_opt(&game_root.join("Audio/Frontend/CrsrUp.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/crsrup.wav"));
    let ui_cursor_down = load_clip_opt(&game_root.join("Audio/Frontend/CrsrDown.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/crsrdown.wav"));
    let ui_confirm = load_clip_opt(&game_root.join("Audio/Frontend/MenuNext.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/menunext.wav"));
    let ui_back = load_clip_opt(&game_root.join("Audio/Frontend/MenuPrev.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/menuprev.wav"));
    let ui_error = load_clip_opt(&game_root.join("Audio/Frontend/Error.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/error.wav"));
    let codriver_preview_go = countdown[0]
        .clone()
        .or_else(|| load_dat_clip(dat, "game/go.wav"));
    let codriver_preview_polish_go = load_clip_opt(&game_root.join("Audio/Game/PolishGo.wav"))
        .or_else(|| load_dat_clip(dat, "game/polishgo.wav"));

    SoundEffectBank {
        countdown,
        countdown_fallback,
        dogring,
        gear_changes,
        bov,
        bangs,
        exhaust_pops,
        squeeks,
        engine_fire,
        suspension_hits,
        impacts_ranged,
        impacts_hard,
        impacts_wood,
        impacts_panel,
        impacts_soft,
        impacts_glass,
        impacts_shatter,
        impacts_birdstrike,
        damage_speech,
        incident_chopper,
        incident_sendheli,
        incident_wrong_way,
        impact_speech,
        siren,
        wiper_up,
        wiper_down,
        wiper_eng,
        ui_cursor_up,
        ui_cursor_down,
        ui_confirm,
        ui_back,
        ui_error,
        codriver_preview_go,
        codriver_preview_polish_go,
    }
}

/// Exact unsigned 16-bit midpoint silence matching `f32_to_u16(0.0) == 32_768`.
pub const U16_SILENCE: u16 = 32_768;

#[inline]
fn f32_to_i16(src: f32) -> i16 {
    let clamped = if src.is_finite() {
        src.clamp(-1.0, 1.0)
    } else {
        0.0
    };
    (clamped * f32::from(i16::MAX)).round() as i16
}

#[inline]
fn f32_to_u16(src: f32) -> u16 {
    let clamped = if src.is_finite() {
        src.clamp(-1.0, 1.0)
    } else {
        0.0
    };
    ((clamped * 0.5 + 0.5) * f32::from(u16::MAX)).round() as u16
}

/// Zero-alloc fixed-stack-chunk converter from `MixerState` into `i16` output buffer (RT-safe),
/// preserving complete frames for ANY channel count including `channels > 512` and zeroing tails.
pub fn mix_into_i16_zero_alloc(mixer: &mut MixerState, data: &mut [i16], channels: usize) {
    if channels == 0 {
        data.fill(0);
        return;
    }
    const STACK_SAMPLES: usize = 512;
    if channels > STACK_SAMPLES {
        let mut stereo = [0.0f32; 2];
        let mut chunks = data.chunks_exact_mut(channels);
        for frame in chunks.by_ref() {
            mixer.mix_interleaved(&mut stereo, 2);
            frame[0] = f32_to_i16(stereo[0]);
            frame[1] = f32_to_i16(stereo[1]);
            frame[2..].fill(0);
        }
        chunks.into_remainder().fill(0);
        return;
    }

    let frames_per_chunk = STACK_SAMPLES / channels;
    let chunk_samples = frames_per_chunk * channels;
    let mut stack_buf = [0.0f32; STACK_SAMPLES];

    let mut offset = 0usize;
    let full_len = (data.len() / channels) * channels;
    while offset < full_len {
        let n = (full_len - offset).min(chunk_samples);
        let slice = &mut stack_buf[..n];
        mixer.mix_interleaved(slice, channels);
        for (dst, &src) in data[offset..offset + n].iter_mut().zip(slice.iter()) {
            *dst = f32_to_i16(src);
        }
        offset += n;
    }
    if full_len < data.len() {
        data[full_len..].fill(0);
    }
}

/// Zero-alloc fixed-stack-chunk converter from `MixerState` into `u16` output buffer (RT-safe),
/// preserving complete frames for ANY channel count including `channels > 512` and filling silence
/// with `U16_SILENCE` (`32_768`).
pub fn mix_into_u16_zero_alloc(mixer: &mut MixerState, data: &mut [u16], channels: usize) {
    if channels == 0 {
        data.fill(U16_SILENCE);
        return;
    }
    const STACK_SAMPLES: usize = 512;
    if channels > STACK_SAMPLES {
        let mut stereo = [0.0f32; 2];
        let mut chunks = data.chunks_exact_mut(channels);
        for frame in chunks.by_ref() {
            mixer.mix_interleaved(&mut stereo, 2);
            frame[0] = f32_to_u16(stereo[0]);
            frame[1] = f32_to_u16(stereo[1]);
            frame[2..].fill(U16_SILENCE);
        }
        chunks.into_remainder().fill(U16_SILENCE);
        return;
    }

    let frames_per_chunk = STACK_SAMPLES / channels;
    let chunk_samples = frames_per_chunk * channels;
    let mut stack_buf = [0.0f32; STACK_SAMPLES];

    let mut offset = 0usize;
    let full_len = (data.len() / channels) * channels;
    while offset < full_len {
        let n = (full_len - offset).min(chunk_samples);
        let slice = &mut stack_buf[..n];
        mixer.mix_interleaved(slice, channels);
        for (dst, &src) in data[offset..offset + n].iter_mut().zip(slice.iter()) {
            *dst = f32_to_u16(src);
        }
        offset += n;
    }
    if full_len < data.len() {
        data[full_len..].fill(U16_SILENCE);
    }
}

#[inline]
fn f32_to_i32(sample: f32) -> i32 {
    if !sample.is_finite() {
        return 0;
    }
    let clamped = f64::from(sample.clamp(-1.0, 1.0));
    (clamped * 2_147_483_647.0).round() as i32
}

/// Zero-allocation RT callback helper for `SampleFormat::I32` (`S32_LE` Linux ALSA/PipeWire USB DACs
/// and HDMI/DP audio sinks).
pub fn mix_into_i32_zero_alloc(mixer: &mut MixerState, data: &mut [i32], channels: usize) {
    if data.is_empty() {
        return;
    }
    if channels == 0 {
        data.fill(0);
        return;
    }
    const STACK_SAMPLES: usize = 512;
    if channels > STACK_SAMPLES {
        let mut stereo = [0.0f32; 2];
        let mut chunks = data.chunks_exact_mut(channels);
        for frame in chunks.by_ref() {
            mixer.mix_interleaved(&mut stereo, 2);
            frame[0] = f32_to_i32(stereo[0]);
            frame[1] = f32_to_i32(stereo[1]);
            frame[2..].fill(0);
        }
        chunks.into_remainder().fill(0);
        return;
    }

    let frames_per_chunk = STACK_SAMPLES / channels;
    let chunk_samples = frames_per_chunk * channels;
    let mut stack_buf = [0.0f32; STACK_SAMPLES];

    let mut offset = 0usize;
    let full_len = (data.len() / channels) * channels;
    while offset < full_len {
        let n = (full_len - offset).min(chunk_samples);
        let slice = &mut stack_buf[..n];
        mixer.mix_interleaved(slice, channels);
        for (dst, &src) in data[offset..offset + n].iter_mut().zip(slice.iter()) {
            *dst = f32_to_i32(src);
        }
        offset += n;
    }
    if full_len < data.len() {
        data[full_len..].fill(0);
    }
}

/// Selects the optimal output stream config from supported ranges, preferring stereo `48_000` Hz
/// (then `44_100` Hz, then closest rate to `48_000` Hz) and `F32 > I16 > I32 > U16`.
#[cfg(not(target_os = "linux"))]
pub(crate) fn choose_best_output_config(
    ranges: impl IntoIterator<Item = cpal::SupportedStreamConfigRange>,
) -> Option<cpal::SupportedStreamConfig> {
    type CandidateKey = (u8, u8, u64, u8, u16);
    let mut best: Option<(CandidateKey, cpal::SupportedStreamConfig)> = None;
    for range in ranges {
        let fmt_rank = match range.sample_format() {
            SampleFormat::F32 => 0u8,
            SampleFormat::I16 => 1u8,
            SampleFormat::I32 => 2u8,
            SampleFormat::U16 => 3u8,
            _ => continue,
        };
        let min_sr = range.min_sample_rate();
        let max_sr = range.max_sample_rate();
        if min_sr == 0 || max_sr < min_sr {
            continue;
        }
        let (rate_rank, chosen_sr) = if min_sr <= 48_000 && 48_000 <= max_sr {
            (0u8, 48_000u32)
        } else if min_sr <= 44_100 && 44_100 <= max_sr {
            (1u8, 44_100u32)
        } else {
            (2u8, 48_000u32.clamp(min_sr, max_sr))
        };
        let channels = range.channels();
        if channels == 0 {
            continue;
        }
        let ch_rank = if channels == 2 {
            0u8
        } else if channels > 2 {
            1u8
        } else {
            2u8
        };
        let rate_dist = u64::from(chosen_sr.abs_diff(48_000));
        let key = (ch_rank, rate_rank, rate_dist, fmt_rank, channels);
        if best.as_ref().is_none_or(|(best_key, _)| key < *best_key) {
            best = Some((key, range.with_sample_rate(chosen_sr)));
        }
    }
    best.map(|(_, cfg)| cfg)
}

#[cfg(not(target_os = "linux"))]
fn select_preferred_output_config(
    device: &cpal::Device,
) -> std::result::Result<cpal::SupportedStreamConfig, String> {
    if let Ok(ranges) = device.supported_output_configs()
        && let Some(best) = choose_best_output_config(ranges)
    {
        return Ok(best);
    }
    device.default_output_config().map_err(|e| e.to_string())
}

#[cfg(not(target_os = "linux"))]
fn output_device_priority(name: &str) -> u8 {
    let low = name.to_ascii_lowercase();
    if low == "pipewire" || low.contains("pipewire") {
        0
    } else if low == "pulse" || low.contains("pulse") {
        1
    } else if low == "default" {
        2
    } else if low.starts_with("sysdefault") {
        3
    } else {
        4
    }
}

/// Helper encapsulating stream-build/play failure recovery so callers always retain their prepared
/// `MixerState` (tested directly by injecting synthetic device failures).
pub fn recover_mixer_on_stream_error<T, E: ToString>(
    mixer_arc: Arc<Mutex<MixerState>>,
    result: std::result::Result<T, E>,
) -> std::result::Result<T, (AudioError, Box<MixerState>)> {
    match result {
        Ok(v) => Ok(v),
        Err(e) => {
            let msg = e.to_string();
            let recovered = match Arc::try_unwrap(mixer_arc) {
                Ok(m) => m.into_inner().unwrap_or_else(|p| p.into_inner()),
                Err(arc) => {
                    // Fallback only if external holder still exists (should never occur after stream drop).
                    let _ = arc;
                    MixerState::new(
                        48_000.0,
                        EngineSynth::load_for_car(Path::new(""), ""),
                        [None, None, None],
                        [None, None, None],
                    )
                }
            };
            Err((AudioError::Device(msg), Box::new(recovered)))
        }
    }
}

/// Production stream-open orchestration seam: prepares `mixer` at `sample_rate`, pre-warms its
/// `Mutex` off the RT thread, invokes `build_stream` with the callback `Arc`, calls `play_stream`,
/// and guarantees lossless `MixerState` recovery on either build OR play failure.
pub fn open_stream_with<S, EBuild, EPlay, FBuild, FPlay>(
    mut mixer: MixerState,
    sample_rate: u32,
    build_stream: FBuild,
    play_stream: FPlay,
) -> std::result::Result<(S, u32), (AudioError, Box<MixerState>)>
where
    EBuild: ToString,
    EPlay: ToString,
    FBuild: FnOnce(Arc<Mutex<MixerState>>) -> std::result::Result<S, EBuild>,
    FPlay: FnOnce(&S) -> std::result::Result<(), EPlay>,
{
    // Pre-prepare ALL DSP chains & delay lines at the negotiated rate BEFORE starting the stream!
    mixer.prepare(sample_rate as f32);

    // Hold `MixerState` in an `Arc<Mutex<_>>` so that if `build_stream` or `play_stream`
    // fails, dropping the failed stream releases the closure and `Arc::try_unwrap` hands back the
    // exact prepared `MixerState` with zero loss of FMOD/ENG bank or ambient clips.
    let mixer_arc = Arc::new(Mutex::new(mixer));
    // Pre-initialize lazy Mutex OnceBox off the RT thread before handing to audio callback.
    drop(mixer_arc.lock());
    let cb_mixer = Arc::clone(&mixer_arc);

    let stream = match build_stream(cb_mixer) {
        Ok(s) => s,
        Err(e) => return recover_mixer_on_stream_error(mixer_arc, Err(e)),
    };

    if let Err(e) = play_stream(&stream) {
        drop(stream);
        return recover_mixer_on_stream_error(mixer_arc, Err(e));
    }
    Ok((stream, sample_rate))
}

#[cfg(not(target_os = "linux"))]
fn open_cpal_stream_on_device(
    device: &cpal::Device,
    mixer: MixerState,
    shared_params: Arc<AtomicVehicleParams>,
    mailbox: Arc<AudioMailbox>,
) -> std::result::Result<(AudioOutputStream, u32), (AudioError, Box<MixerState>)> {
    let supported = match select_preferred_output_config(device) {
        Ok(cfg) => cfg,
        Err(e) => return Err((AudioError::Device(e), Box::new(mixer))),
    };
    let sample_rate = supported.sample_rate();
    let channels = usize::from(supported.channels());
    let sample_format = supported.sample_format();
    let config: cpal::StreamConfig = supported.into();
    let err_logged = Arc::new(AtomicBool::new(false));

    open_stream_with(
        mixer,
        sample_rate,
        |cb_mixer| {
            let err_logged_cb = Arc::clone(&err_logged);
            let err_fn = move |err| {
                if !err_logged_cb.swap(true, Ordering::Relaxed) {
                    eprintln!("cpal audio stream error (further errors suppressed): {err}");
                }
            };
            match sample_format {
                SampleFormat::F32 => device
                    .build_output_stream(
                        config,
                        move |data: &mut [f32], _| {
                            if let Ok(mut m) = cb_mixer.try_lock() {
                                sync_mixer_inputs(&mut m, &shared_params, &mailbox);
                                m.mix_interleaved(data, channels);
                            } else {
                                data.fill(0.0);
                            }
                        },
                        err_fn,
                        None,
                    )
                    .map_err(|e| e.to_string()),
                SampleFormat::I16 => device
                    .build_output_stream(
                        config,
                        move |data: &mut [i16], _| {
                            if let Ok(mut m) = cb_mixer.try_lock() {
                                sync_mixer_inputs(&mut m, &shared_params, &mailbox);
                                mix_into_i16_zero_alloc(&mut m, data, channels);
                            } else {
                                data.fill(0);
                            }
                        },
                        err_fn,
                        None,
                    )
                    .map_err(|e| e.to_string()),
                SampleFormat::I32 => device
                    .build_output_stream(
                        config,
                        move |data: &mut [i32], _| {
                            if let Ok(mut m) = cb_mixer.try_lock() {
                                sync_mixer_inputs(&mut m, &shared_params, &mailbox);
                                mix_into_i32_zero_alloc(&mut m, data, channels);
                            } else {
                                data.fill(0);
                            }
                        },
                        err_fn,
                        None,
                    )
                    .map_err(|e| e.to_string()),
                SampleFormat::U16 => device
                    .build_output_stream(
                        config,
                        move |data: &mut [u16], _| {
                            if let Ok(mut m) = cb_mixer.try_lock() {
                                sync_mixer_inputs(&mut m, &shared_params, &mailbox);
                                mix_into_u16_zero_alloc(&mut m, data, channels);
                            } else {
                                data.fill(U16_SILENCE);
                            }
                        },
                        err_fn,
                        None,
                    )
                    .map_err(|e| e.to_string()),
                other => Err(format!("unsupported cpal sample format {other:?}")),
            }
        },
        |stream| stream.play(),
    )
}

pub(crate) fn open_stream_across_hosts<H, S, F>(
    hosts: impl IntoIterator<Item = H>,
    mut mixer: MixerState,
    mut try_host: F,
) -> std::result::Result<(S, u32), (AudioError, Box<MixerState>)>
where
    F: FnMut(H, MixerState) -> std::result::Result<(S, u32), (AudioError, Box<MixerState>)>,
{
    let mut last_err: Option<AudioError> = None;
    for host in hosts {
        match try_host(host, mixer) {
            Ok(opened) => return Ok(opened),
            Err((err, recovered)) => {
                last_err = Some(err);
                mixer = *recovered;
            }
        }
    }
    Err((
        last_err.unwrap_or_else(|| AudioError::Device("no available audio hosts".to_string())),
        Box::new(mixer),
    ))
}

#[cfg(not(target_os = "linux"))]
fn open_cpal_stream_on_host(
    host: &cpal::Host,
    mut mixer: MixerState,
    shared_params: Arc<AtomicVehicleParams>,
    mailbox: Arc<AudioMailbox>,
) -> std::result::Result<(AudioOutputStream, u32), (AudioError, Box<MixerState>)> {
    let mut default_name: Option<String> = None;
    let mut last_err: Option<AudioError> = None;

    // Try the default output device FIRST before calling `host.output_devices()`.
    // On Linux ALSA, `output_devices()` opens playback+capture handles for every PCM hint;
    // trying the default device first avoids self-inflicted `EBUSY` on exclusive DACs and
    // unnecessary ALSA hint probing on the PipeWire/PulseAudio happy path (`AX3-1`).
    if let Some(dev) = host.default_output_device() {
        default_name = dev.description().ok().map(|d| d.name().to_string());
        match open_cpal_stream_on_device(
            &dev,
            mixer,
            Arc::clone(&shared_params),
            Arc::clone(&mailbox),
        ) {
            Ok(opened) => return Ok(opened),
            Err((err, recovered)) => {
                last_err = Some(err);
                mixer = *recovered;
            }
        }
        // `dev` drops here before enumerating fallback devices.
    }

    let mut extras: Vec<(u8, String, cpal::Device)> = Vec::new();
    if let Ok(devs) = host.output_devices() {
        for dev in devs {
            let name = dev
                .description()
                .ok()
                .map(|d| d.name().to_string())
                .unwrap_or_default();
            if default_name.as_deref().is_some_and(|dn| dn == name) {
                continue;
            }
            extras.push((output_device_priority(&name), name, dev));
        }
        extras.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
    }

    if extras.is_empty() && last_err.is_none() {
        return Err((
            AudioError::Device("no output audio devices available".to_string()),
            Box::new(mixer),
        ));
    }

    for (_, _, device) in extras {
        match open_cpal_stream_on_device(
            &device,
            mixer,
            Arc::clone(&shared_params),
            Arc::clone(&mailbox),
        ) {
            Ok(opened) => return Ok(opened),
            Err((err, recovered)) => {
                last_err = Some(err);
                mixer = *recovered;
            }
        }
    }
    Err((
        last_err.unwrap_or_else(|| AudioError::Device("no usable output audio device".to_string())),
        Box::new(mixer),
    ))
}

#[cfg(not(target_os = "linux"))]
fn open_output_stream(
    mixer: MixerState,
    shared_params: Arc<AtomicVehicleParams>,
    mailbox: Arc<AudioMailbox>,
) -> std::result::Result<(AudioOutputStream, u32), (AudioError, Box<MixerState>)> {
    // Try every available host in `cpal`'s native priority order (`CoreAudio` on macOS;
    // `WASAPI` on Windows), losslessly carrying `MixerState` to the next backend if needed.
    let mut hosts: Vec<cpal::Host> = cpal::available_hosts()
        .into_iter()
        .filter_map(|id| cpal::host_from_id(id).ok())
        .collect();
    if hosts.is_empty() {
        hosts.push(cpal::default_host());
    }
    open_stream_across_hosts(hosts, mixer, |host, m| {
        open_cpal_stream_on_host(&host, m, Arc::clone(&shared_params), Arc::clone(&mailbox))
    })
}

#[cfg(target_os = "linux")]
fn open_output_stream(
    mixer: MixerState,
    shared_params: Arc<AtomicVehicleParams>,
    mailbox: Arc<AudioMailbox>,
) -> std::result::Result<(AudioOutputStream, u32), (AudioError, Box<MixerState>)> {
    linux_audio::open_linux_output_stream(mixer, shared_params, mailbox)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Verifies that generation-ordered reset prevents any pre-reset Stage/CoDriver command from
    /// surviving into post-reset audio callbacks, even if a stale gen-0 command somehow remained
    /// in the queue when `reset_generation` advanced (Sol R1 #1 forced-interleaving regression).
    #[test]
    fn generation_ordered_reset_discards_stale_cues_without_rt_drop() {
        let engine = EngineSynth::from_eng(
            "synthetic".to_string(),
            &rbr_formats::eng::EngSound {
                version: 0x100,
                parts: Vec::new(),
                trailing_curve_a: Vec::new(),
                trailing_curve_b: Vec::new(),
            },
            None,
        );
        let mut mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
        let shared = AtomicVehicleParams::new(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            master_volume: 1.0,
            ..AudioVehicleParams::default()
        });
        let mailbox = AudioMailbox::new();

        let loud = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.8; 4096],
        });
        let ui_click = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.5; 256],
        });

        // Enqueue a gen-0 Stage cue and a gen-0 UI cue, then trigger stage reset.
        mailbox.push_bounded(AudioCommand::PlayOneShot {
            clip: Arc::clone(&loud),
            gain: 0.9,
            pitch: 1.0,
            pan: 0.0,
            bus: VoiceBus::Stage,
            exterior_origin: false,
            distance_bus: DistanceBus::None,
            svf_cutoff_hz: 0.0,
        });
        mailbox.push_bounded(AudioCommand::PlayOneShot {
            clip: Arc::clone(&ui_click),
            gain: 0.6,
            pitch: 1.0,
            pan: 0.0,
            bus: VoiceBus::Ui,
            exterior_origin: false,
            distance_bus: DistanceBus::None,
            svf_cutoff_hz: 0.0,
        });
        mailbox.request_stage_reset_with_gear(1, &shared);

        // Also inject a synthetic stale gen-0 Stage command directly into `inner.queue` to prove
        // the RT consumer's generation fence discards it cleanly into `inner.retired`!
        {
            let mut inner = mailbox.inner.lock().unwrap();
            inner.queue.push_back((
                0,
                AudioCommand::PlayOneShot {
                    clip: Arc::clone(&loud),
                    gain: 0.9,
                    pitch: 1.0,
                    pan: 0.0,
                    bus: VoiceBus::Stage,
                    exterior_origin: false,
                    distance_bus: DistanceBus::None,
                    svf_cutoff_hz: 0.0,
                },
            ));
        }

        // Callback executes reset, preserves UI click, and discards stale gen-0 Stage cue!
        sync_mixer_inputs(&mut mixer, &shared, &mailbox);
        let mut buf = vec![0.0f32; 512 * 2];
        mixer.mix_interleaved(&mut buf, 2);
        // First 256 frames contain UI click; frames 300..512 MUST be completely silent (0.0)!
        let tail_peak = buf[300 * 2..]
            .iter()
            .fold(0.0f32, |acc, &x| acc.max(x.abs()));
        assert!(
            tail_peak < 1e-6,
            "stale pre-reset Stage cue leaked after reset: tail_peak={tail_peak}"
        );
        // The stale cue was moved to `inner.retired`, NOT dropped!
        assert!(
            !mailbox.inner.lock().unwrap().retired.is_empty(),
            "stale gen-0 Stage clip must be retired off-thread rather than dropped on RT thread"
        );
        mailbox.reclaim_off_thread();
    }

    /// Verifies Sol R2 #1 forced-interleaving invariant under Miri: even if `mixer.params` and
    /// `shared_params` previously held gear 2 while a reset to gear 4 is requested (including
    /// when the RT callback observes the reset token before `shared_params.gear_idx` updates),
    /// `sync_mixer_inputs` aligns both `mixer.params.gear_idx` and `reset_stage_state_with_gear`
    /// to destination gear 4 with zero stale-gear acknowledgement!
    #[test]
    fn reset_token_carries_destination_gear_atomically_across_interleaving() {
        let engine = EngineSynth::from_eng(
            "synthetic".to_string(),
            &rbr_formats::eng::EngSound {
                version: 0x100,
                parts: Vec::new(),
                trailing_curve_a: Vec::new(),
                trailing_curve_b: Vec::new(),
            },
            None,
        );
        let mut mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
        let shared = AtomicVehicleParams::new(AudioVehicleParams {
            gear_idx: 2,
            engine_rpm: 0.0,
            engine_running: false,
            ..AudioVehicleParams::default()
        });
        let mailbox = AudioMailbox::new();

        // Initial callback synchronizes to gear 2.
        sync_mixer_inputs(&mut mixer, &shared, &mailbox);
        assert_eq!(mixer.params.gear_idx, 2);

        // Simulate the exact race window where `reset_token` publishes `(gen=1, gear=4)` BEFORE
        // `shared.gear_token` finishes updating from `(gen=0, gear=2)` to `(gen=1, gear=4)`!
        mailbox
            .reset_token
            .store(pack_reset_token(1, 4), Ordering::Release);
        {
            let mut inner = mailbox.inner.lock().unwrap();
            inner.current_generation = 1;
            inner.reset_gear_idx = 4;
        }
        // Callback #1 sees `target_gen (1) != applied_gen (0)` -> aligns to gear 4.
        sync_mixer_inputs(&mut mixer, &shared, &mailbox);
        assert_eq!(
            mixer.params.gear_idx, 4,
            "RT callback #1 must apply destination gear 4 from reset_token even if shared_params still held stale gear 2"
        );
        // Callback #2 runs BEFORE producer completes `shared.gear_token` write (Sol R3 #1):
        // MUST STILL hold gear 4 (never revert to stale gen-0 gear 2!).
        sync_mixer_inputs(&mut mixer, &shared, &mailbox);
        assert_eq!(
            mixer.params.gear_idx, 4,
            "RT callback #2 before gear_token publication must keep destination gear 4 (no 4->2 revert!)"
        );

        // Now complete producer write of `shared.gear_token = (gen=1, gear=4)` and verify subsequent
        // real post-reset shift to `(gen=1, gear=5)` IS accepted.
        shared.store_gear_with_gen(1, 4);
        sync_mixer_inputs(&mut mixer, &shared, &mailbox);
        assert_eq!(mixer.params.gear_idx, 4);

        shared.store_gear_with_gen(1, 5);
        sync_mixer_inputs(&mut mixer, &shared, &mailbox);
        assert_eq!(mixer.params.gear_idx, 5);

        // Standard API `request_stage_reset_with_gear(3, &shared)` updates both atomically.
        mailbox.request_stage_reset_with_gear(3, &shared);
        sync_mixer_inputs(&mut mixer, &shared, &mailbox);
        assert_eq!(mixer.params.gear_idx, 3);
    }

    #[test]
    fn audio_reset_stage_for_state_no_phantom_prop_or_water_sfx() {
        let mut engine = AudioEngine::new(Path::new("/nonexistent_rbr_test_root"), "XSARA", true);
        let dummy_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.4; 512],
        });
        // Prime SFX slots + a pending co-driver clip so phantom triggers would enqueue real commands.
        engine.sfx.impacts_wood.push(Arc::clone(&dummy_clip));
        engine
            .mailbox
            .push_bounded(AudioCommand::EnqueueCodriverClip(Arc::clone(&dummy_clip)));

        let mut vehicle = VehicleState {
            gear_idx: 4,
            speed_kmh: 65.0,
            forward_speed_mps: 18.0,
            water_depth_m: 0.25,
            broken_props_count: 3,
            ..VehicleState::default()
        };
        vehicle.linear_vel_phys = glam::Vec3::new(0.0, -18.0, 0.0);

        engine.reset_stage_audio_for_state(&vehicle);
        assert_eq!(engine.prev_broken_props, 3);
        assert!(engine.prev_water_depth > 0.5);
        assert_eq!(engine.shared_params.load_gear(), 4);
        assert!(
            engine.mailbox.inner.lock().unwrap().queue.is_empty(),
            "stage reset must clear queued co-driver speech"
        );

        // Immediately updating spatial audio with the restored state must emit 0 phantom impacts/splashes.
        engine.update_vehicle_spatial(
            &vehicle,
            &CarInputs::default(),
            [SurfaceType::Gravel; 4],
            false,
            5.0,
            15.0,
            0.0,
            [0.0; 4],
        );
        assert!(
            engine.mailbox.inner.lock().unwrap().queue.is_empty(),
            "restored broken_props_count and water_depth_m must not trigger phantom frame-1 SFX"
        );
    }

    #[test]
    fn load_sound_effect_bank_loads_real_shipped_bov_bangs_impacts_speech_and_ambience() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("audio.dat").is_file() {
            return;
        }
        let dat_bytes = std::fs::read(root.join("audio.dat")).expect("read audio.dat");
        let dat_arc = DatArchive::parse(&dat_bytes).expect("parse audio.dat");
        let dat = Some((dat_bytes.as_slice(), &dat_arc));

        // 1. All 7 retail locales decode 8/8 `Broken/*` + `snd_chopper.wav` cleanly.
        for (pack, expected_loc, expected_rate) in [
            (Some("english/male/default"), "Eng", 11_025u32),
            (Some("french/male/christophe"), "Fre", 8_000u32),
            (Some("german/male/default"), "Ger", 8_000u32),
            (Some("italian/male/default"), "Ita", 8_000u32),
            (Some("spanish/male/default"), "Spa", 8_000u32),
            (Some("czech/male/default"), "Czh", 11_025u32),
            (Some("polish/male/default"), "Pol", 11_025u32),
            (Some("unknown/custom"), "Eng", 11_025u32),
        ] {
            let loc = locale_dir_for_voice_pack(pack);
            assert_eq!(loc, expected_loc);
            let (dmg, chop) = load_localized_speech_clips(&root, dat, loc);
            for (i, clip_opt) in dmg.iter().enumerate() {
                let clip = clip_opt
                    .as_ref()
                    .unwrap_or_else(|| panic!("missing Broken/{loc}/[{}] clip", DamageSpeechKind::ALL[i].clip_stem()));
                assert_eq!(clip.sample_rate, expected_rate, "locale {loc} rate");
                assert!(!clip.samples.is_empty());
                assert!(clip.samples.iter().all(|s| s.is_finite()));
            }
            let chop_clip = chop.expect("snd_chopper.wav must decode for every locale");
            assert_eq!(chop_clip.sample_rate, 11_025);
            assert!(chop_clip.samples.len() > 10_000);
        }

        // 2. SoundEffectBank loads BOV, Bangs, Impacts, Suspension, Incident, ImpactSpeech, Siren.
        let bank = load_sound_effect_bank(&root, dat, 48_000, "Eng");
        assert!(!bank.bov.is_empty(), "BlowOffValve.wav must load from shipped assets");
        assert!(!bank.bangs.is_empty(), "Bang/*.wav must load from shipped assets");
        assert!(!bank.suspension_hits.is_empty(), "Effects.ini Suspen/*.wav must load");
        assert!(!bank.impacts_hard.is_empty(), "Impact/Heavy+Medium must load from shipped assets");
        assert!(!bank.impacts_panel.is_empty(), "Impact/SoftMet must load from shipped assets");
        assert!(!bank.impacts_soft.is_empty(), "Impact/Soft+Offroad must load from shipped assets");
        assert!(bank.incident_sendheli.is_some(), "sendheli.ogg must load");
        assert_eq!(bank.incident_wrong_way.len(), 2, "w_way1/2.ogg must load");
        assert_eq!(bank.impact_speech.len(), 2, "ugh/ughhard.wav must load");
        assert!(bank.siren.is_some(), "Ambient/siren.wav must load");

        // 3. AmbientAudioClips loads loose RSF birds (> 3 s), heli_g/heli_r with exact `smpl` loops,
        //    and Service Park bg + 5 workshop FX.
        let (amb, _, _, _) = load_ambient_clips(&root, dat, None);
        assert_eq!(amb.birds.len(), 7, "europe.ini must load all 7 birds");
        let dur0 = amb.birds[0].samples.len() as f32 / amb.birds[0].sample_rate as f32;
        assert!(
            dur0 > 3.0,
            "loose RSF Audio/Ambient/Europe/bird01.wav (>3s) must override audio.dat, got {dur0:.2}s"
        );
        assert!(amb.heli_interior.is_some());
        assert_eq!(amb.heli_interior_loop, Some((0, 59_004)));
        assert!(amb.heli_exterior.is_some());
        assert_eq!(amb.heli_exterior_loop, Some((0, 62_975)));
        assert!(amb.service_bg.is_some(), "Service/bg.wav must load");
        assert_eq!(amb.service_fx.len(), 5, "Service.ini must load all 5 workshop FX");
    }

    #[test]
    fn retail_speech_priority_interior_gate_replay_suppression_birds_heli_service_and_car_eq() {
        let make_tone = |freq_hz: f32, frames: usize, amp: f32| {
            Arc::new(AudioClip {
                sample_rate: 48_000,
                samples: (0..frames)
                    .map(|i| amp * ((i as f32 / 48_000.0) * freq_hz * std::f32::consts::TAU).sin())
                    .collect(),
            })
        };
        let rms_buf = |buf: &[f32]| -> f32 {
            let sum: f32 = buf.iter().map(|s| s * s).sum();
            (sum / buf.len().max(1) as f32).sqrt()
        };

        // 1. Retail speech priority (`RBR!0x004dd4d0` Damage ahead of queued PaceNotes) and
        //    interior-only `ImpactReaction` queue purge (`RBR!0x004b29fd`).
        let pace_clip = make_tone(440.0, 2400, 0.5);
        let dmg_clip = make_tone(880.0, 2400, 0.5);
        let ugh_clip = make_tone(220.0, 1200, 0.8);
        let eng = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
        let mut mixer = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None]);
        mixer.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            interior_view: false,
            ..AudioVehicleParams::default()
        });
        assert!(mixer.try_enqueue_codriver_clip(Arc::clone(&pace_clip)).is_ok());
        assert!(
            mixer
                .try_enqueue_speech_clip(Arc::clone(&dmg_clip), SpeechPriority::Damage, 0.92)
                .is_ok()
        );
        // Exterior view: ImpactReaction MUST NOT play or purge speech (silently retired!).
        assert!(mixer.try_play_impact_reaction(Arc::clone(&ugh_clip), 0.5).is_ok());
        assert!(!mixer.has_active_impact_reaction());
        let mut out_a = vec![0.0f32; 2400 * 2];
        mixer.mix_interleaved(&mut out_a, 2);
        assert!(rms_buf(&out_a) > 0.1, "active Damage clip (promoted ahead of queued PaceNote) must play unbroken");
        // Now switch to interior view and fire ImpactReaction while PaceNote is queued:
        // Retail `RBR!0x004b29fd` purges queued speech and plays ImpactReaction cleanly.
        mixer.params.interior_view = true;
        assert!(mixer.try_play_impact_reaction(Arc::clone(&ugh_clip), 0.7).is_ok());
        assert!(mixer.has_active_impact_reaction());
        let mut out_b = vec![0.0f32; 1200 * 2];
        mixer.mix_interleaved(&mut out_b, 2);
        assert!(rms_buf(&out_b) > 0.1, "interior ImpactReaction must render cleanly");
        // After the 1200-frame ImpactReaction finishes, the purged queued PaceNote must NOT speak!
        let mut out_c = vec![0.0f32; 4800 * 2];
        mixer.mix_interleaved(&mut out_c, 2);
        assert!(
            rms_buf(&out_c) < 1e-4,
            "ImpactReaction must purge queued stale pacenotes (got rms={:.5})",
            rms_buf(&out_c)
        );

        // 2. Ambient birds: silent inside & at dist <= 50m, audible in external TV cam dist > 50m,
        //    frozen when vehicle_paused = true, scaled by `audio.ini[AMP::SOUNDS].Bird`.
        let bird_clip = make_tone(2400.0, 4800, 0.8);
        let heli_clip = make_tone(120.0, 4800, 0.6);
        let svc_bg = make_tone(300.0, 4800, 0.6);
        let svc_fx = make_tone(1100.0, 2400, 0.7);
        let make_amb_mixer = |bird_amp: f32, heli_amp: f32| {
            let mut cfg = AudioIniConfig::default();
            cfg.amp.bird = bird_amp;
            cfg.amp.helicopter = heli_amp;
            let e = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
            MixerState::new(48_000.0, e, [None, None, None], [None, None, None])
                .with_ambient_clips(AmbientAudioClips {
                    birds: vec![Arc::clone(&bird_clip)],
                    heli_exterior: Some(Arc::clone(&heli_clip)),
                    heli_exterior_loop: Some((0, 4000)),
                    service_bg: Some(Arc::clone(&svc_bg)),
                    service_fx: vec![Arc::clone(&svc_fx)],
                    ..AmbientAudioClips::default()
                })
                .with_audio_ini(&cfg, None)
        };
        // Birds silent at 40m (< 50m) even on TV cam:
        let mut m_near = make_amb_mixer(1.0, 0.0);
        m_near.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            tv_cam_active: true,
            camera_distance_m: 40.0,
            ..AudioVehicleParams::default()
        });
        let mut buf_near = vec![0.0f32; 110_000 * 2];
        m_near.mix_interleaved(&mut buf_near, 2);
        assert!(rms_buf(&buf_near) < 1e-5, "birds must stay silent at dist <= 50m");

        // Birds silent outside Replay even on external TV cam at 80m (`RBR!0x004aaf75` `A3-O4-7`):
        let mut m_live_tv = make_amb_mixer(1.0, 0.0);
        m_live_tv.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            tv_cam_active: true,
            music_mode: MusicMode::Off,
            camera_distance_m: 80.0,
            ..AudioVehicleParams::default()
        });
        let mut buf_live_tv = vec![0.0f32; 110_000 * 2];
        m_live_tv.mix_interleaved(&mut buf_live_tv, 2);
        assert!(
            rms_buf(&buf_live_tv) < 1e-5,
            "A3-O4-7: birds must stay silent outside Replay mode"
        );

        // Birds audible at 80m in Replay mode, and silent when Bird=0.0 or paused:
        let mut m_far = make_amb_mixer(1.0, 0.0);
        m_far.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            tv_cam_active: true,
            music_mode: MusicMode::Replay,
            camera_distance_m: 80.0,
            ..AudioVehicleParams::default()
        });
        let mut buf_far = vec![0.0f32; 110_000 * 2];
        m_far.mix_interleaved(&mut buf_far, 2);
        assert!(rms_buf(&buf_far) > 0.01, "birds must chirp at dist > 50m in Replay mode");

        let mut m_zero_bird = make_amb_mixer(0.0, 0.0);
        m_zero_bird.set_params(m_far.params);
        let mut buf_zb = vec![0.0f32; 110_000 * 2];
        m_zero_bird.mix_interleaved(&mut buf_zb, 2);
        assert!(rms_buf(&buf_zb) < 1e-5, "Bird=0.0 in audio.ini must silence birds");

        // Helicopter audible when heli_level=1.0 & Helicopter=1.0, silent when paused or Helicopter=0.0:
        let mut m_heli = make_amb_mixer(0.0, 1.0);
        m_heli.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            heli_level: 1.0,
            ..AudioVehicleParams::default()
        });
        let mut buf_h = vec![0.0f32; 4096 * 2];
        m_heli.mix_interleaved(&mut buf_h, 2);
        assert!(rms_buf(&buf_h) > 0.05, "helicopter loop must render when active");

        // Service Park ambience active only in MusicMode::ServicePark:
        let mut m_svc = make_amb_mixer(0.0, 0.0);
        m_svc.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            vehicle_paused: true,
            music_mode: MusicMode::ServicePark,
            service_ambience_level: 1.0,
            ..AudioVehicleParams::default()
        });
        let mut buf_s = vec![0.0f32; 12_000 * 2];
        m_svc.mix_interleaved(&mut buf_s, 2);
        assert!(rms_buf(&buf_s) > 0.03, "Service Park garage bg must render in ServicePark mode");

        // 3. 10-band Car EQ (`EnableEQOnCars=true`, CAR6 62Hz=+5.0 full load) boosts 62 Hz energy!
        let mut eq_off = RetailCarTenBandEq::default();
        eq_off.prepare(48_000.0);
        let mut eq_on = RetailCarTenBandEq::default();
        eq_on.prepare(48_000.0);
        let mut fullload = [0.0f32; 10];
        fullload[1] = 5.0; // 62 Hz
        eq_on.configure(true, [0.0; 10], fullload);
        let mut rms_off_acc = 0.0f32;
        let mut rms_on_acc = 0.0f32;
        for i in 0..4800 {
            let x = 0.25 * ((i as f32 / 48_000.0) * 62.0 * std::f32::consts::TAU).sin();
            let a = eq_off.process(x, 1.0);
            let b = eq_on.process(x, 1.0);
            if i >= 1200 {
                rms_off_acc += a * a;
                rms_on_acc += b * b;
            }
        }
        assert!(
            rms_on_acc > rms_off_acc * 10.0,
            "CAR6 62Hz=+5.0 boost must strongly amplify 62Hz energy ({rms_on_acc} vs {rms_off_acc})"
        );

        // 4. Replay mode suppresses DamageSpeech, IncidentSpeech, and ImpactReaction on AudioEngine!
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("audio.dat").is_file() {
            let mut ae = AudioEngine::new(&root, "XSARA", true);
            ae.set_music_mode(MusicMode::Replay);
            ae.last_interior_view = true;
            ae.handle_stage_events(&[
                StageEvent::DamageSpeech(DamageSpeechKind::WaterTemp),
                StageEvent::IncidentSpeech(IncidentSpeechKind::SpectatorChopper),
                StageEvent::ImpactReaction { intensity: 1.0 },
            ]);
            assert_eq!(
                ae.pending_command_count(),
                0,
                "Replay mode must suppress DamageSpeech, IncidentSpeech, and ImpactReaction"
            );
            ae.set_music_mode(MusicMode::Off);
            ae.handle_stage_events(&[
                StageEvent::DamageSpeech(DamageSpeechKind::WaterTemp),
                StageEvent::IncidentSpeech(IncidentSpeechKind::SendHeli),
                StageEvent::ImpactReaction { intensity: 1.0 },
            ]);
            assert_eq!(
                ae.pending_command_count(),
                3,
                "Non-replay interior mode must enqueue DamageSpeech, SendHeli, and ImpactReaction"
            );
            // Retail `CRallyIncidentSnd` (`0x004b7d10`): `SpectatorChopper` clears queued speech
            // commands (`DamageSpeech` + `SendHeli`) and emits `ClearSpeech` without enqueuing
            // `snd_chopper.wav` (leaving `ImpactReaction` + `ClearSpeech` = 2 pending commands).
            ae.handle_stage_events(&[StageEvent::IncidentSpeech(
                IncidentSpeechKind::SpectatorChopper,
            )]);
            assert_eq!(
                ae.pending_command_count(),
                2,
                "SpectatorChopper must clear queued speech without enqueuing snd_chopper.wav (0x004b7d10)"
            );

            // 5. Birdstrike audio (`[IMPACT::VARIOUS]` -> `birdhit.wav`) loads from shipped assets
            //    and enforces retail `damage_level >= 2` gate (`RBR!0x005f7670`).
            assert!(
                ae.has_birdstrike_clip(),
                "shipped audio.dat/Audio/Impact/Glass/birdhit.wav must load into impacts_birdstrike"
            );
            let before = ae.pending_command_count();
            assert!(!ae.trigger_birdstrike(0), "Damage Off must suppress birdhit.wav");
            assert!(!ae.trigger_birdstrike(1), "Damage Safe must suppress birdhit.wav");
            assert_eq!(ae.pending_command_count(), before);
            assert!(ae.trigger_birdstrike(2), "Reduced damage must fire birdhit.wav");
            assert!(ae.trigger_birdstrike(3), "Realistic damage must fire birdhit.wav");
            assert_eq!(ae.pending_command_count(), before + 2);
        }
    }

    #[test]
    fn retail_tyre_sound_gain_engine_min_rpm_mute_and_replay_skid_slips() {
        // 1. Exact `CTireSnd::Update` (`RBR!0x004d61be..0x004d6399`): load sensitivity, tarmac
        //    0.5 sub-threshold floor vs loose 0.0 floor, and custom NGP skid threshold gating.
        let (skid_unloaded, g_unloaded) =
            compute_retail_tyre_sound_gain(0.0, 0.5, 20.0, 0.0, false, 1.25, 1.25);
        let (skid_loaded, g_loaded) =
            compute_retail_tyre_sound_gain(5000.0, 0.5, 20.0, 0.0, false, 1.25, 1.25);
        assert!(!skid_unloaded && !skid_loaded);
        assert!(
            g_loaded > g_unloaded * 2.5,
            "5000 N wheel load ({g_loaded:.3}) must be much louder than 0 N unloaded ({g_unloaded:.3})"
        );
        let (_, g_tarmac_sub) =
            compute_retail_tyre_sound_gain(0.0, 0.5, 20.0, 0.0, true, 1.25, 1.25);
        assert!(
            (g_tarmac_sub - g_unloaded - 0.25).abs() < 1e-4,
            "tarmac sub-threshold 0.5 floor must add +0.25 normalized gain (got {g_tarmac_sub:.4} vs {g_unloaded:.4})"
        );
        let (skid_default_thresh, _) =
            compute_retail_tyre_sound_gain(3200.0, 1.10, 20.0, 5.0, true, 1.25, 1.25);
        let (skid_ngp_100, g_ngp_skid) =
            compute_retail_tyre_sound_gain(3200.0, 1.10, 20.0, 5.0, true, 1.00, 1.25);
        assert!(!skid_default_thresh && skid_ngp_100 && g_ngp_skid > 0.3);

        // 2. Engine idle/stall mute floor (`RBR!0x004b06a0` + `NGP!DAT_10185adc = 0.75 * idle_rpm`)
        //    and `.eng` `9000.0 RPM` upper clamp.
        let mut synth = EngineSynth::load_for_car(Path::new("/nonexistent_rbr"), "synthetic");
        let p_bog = AudioVehicleParams {
            engine_rpm: 420.0,
            engine_min_rpm: 600.0, // e.g. 800 RPM idle * 0.75
            engine_running: true,
            ..AudioVehicleParams::default()
        };
        let mut bog_peak = 0.0f32;
        for _ in 0..256 {
            bog_peak = bog_peak.max(synth.next_sample_full(&p_bog, 48_000.0).abs());
        }
        assert_eq!(bog_peak, 0.0, "engine audio must mute below 0.75*idle_rpm floor");

        let p_above = AudioVehicleParams {
            engine_rpm: 750.0,
            interior_view: true,
            ..p_bog
        };
        let mut above_peak = 0.0f32;
        for _ in 0..256 {
            above_peak = above_peak.max(synth.next_sample_full(&p_above, 48_000.0).abs());
        }
        assert!(above_peak > 0.05, "engine audio must sound above 0.75*idle_rpm floor");

        // 3. Replay audio computes real per-wheel slip & slip velocity on locked wheels (instead of 0).
        let mut ae = AudioEngine::new(Path::new("/nonexistent_rbr"), "synthetic", true);
        ae.set_engine_idle_rpm(1000.0);
        assert!((ae.engine_min_rpm() - 750.0).abs() < 1e-4);
        ae.update_replay_frame(&ReplayAudioFrame {
            engine_rpm: 600.0, // below 750 RPM mute floor!
            throttle: 0.0,
            brake: 1.0,
            speed_mps: 25.0,
            gear_idx: 3,
            wheel_speeds_kmh: [0.0, 0.0, 90.0, 90.0], // fronts locked, rears rolling
            wheel_grounded: [true; 4],
            wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
            interior_view: false,
            paused: false,
            camera_distance_m: 4.5,
            camera_cone_deg: 10.0,
            doppler_ratio: 1.0,
            source_pan: 0.0,
            wheel_pans: [-0.55, 0.55, -0.55, 0.55],
            source_azimuth_deg: f32::NAN,
            wheel_azimuths_deg: [f32::NAN; 4],
            has_turbo: false,
            all_wheels_offroad: false,
            door_open_l: false,
            door_open_r: false,
            wheel_surface_ids: [0; 4],
            wheel_bump_vel_mps: [0.0; 4],
        });
        let (loaded, _) = ae.shared_params.load_with_gen();
        assert!(!loaded.engine_running, "replay engine must mute below engine_min_rpm");
        assert!(
            (loaded.master_volume - 0.85).abs() < 1e-6,
            "A3-O3-3: update_replay_frame must use 0.85 master_volume matching live driving (got {})",
            loaded.master_volume
        );
        assert!(loaded.wheel_slips[0] > 2.0 && loaded.wheel_slip_vels_mps[0] > 20.0);
        assert!(loaded.wheel_slips[2] < 0.1 && loaded.wheel_slip_vels_mps[2] < 0.5);

        // `A4-O3-3` (`NGP.dll!0x100ff001` & `0x100ff07b`): NGP 7.5 rev 779 patches vanilla's
        // `0x004ae3c4` (`6->7`) and `0x004ae2ef` (`7->6`) swap at load time, so `SuspensionBroke`
        // enqueues `sus_broke` (idx 5) and `EngineFire` enqueues `weve_got_fire` (idx 6) unswapped.
        let mut ae_dmg = AudioEngine::new(Path::new("/nonexistent_rbr"), "synthetic", true);
        let sus_clip = Arc::new(AudioClip {
            sample_rate: 44_100,
            samples: vec![0.25; 111],
        });
        let fire_clip = Arc::new(AudioClip {
            sample_rate: 44_100,
            samples: vec![0.50; 222],
        });
        ae_dmg.sfx.damage_speech[DamageSpeechKind::SuspensionBroke.index()] = Some(sus_clip);
        ae_dmg.sfx.damage_speech[DamageSpeechKind::EngineFire.index()] = Some(fire_clip);
        ae_dmg.handle_stage_events(&[
            rbr_gameplay::StageEvent::DamageSpeech(DamageSpeechKind::SuspensionBroke),
            rbr_gameplay::StageEvent::DamageSpeech(DamageSpeechKind::EngineFire),
        ]);
        let mut cmds = Vec::new();
        for (_seq, c) in ae_dmg.mailbox.inner.lock().unwrap().queue.drain(..) {
            if let AudioCommand::EnqueueSpeechClip { clip, .. } = c {
                cmds.push(clip.samples.len());
            }
        }
        assert_eq!(
            cmds,
            vec![111, 222],
            "A4-O3-3: NGP patches STAGE-B-S6-1 swap so SuspensionBroke->sus_broke(111) and EngineFire->weve_got_fire(222)"
        );
    }

    #[test]
    fn offroad_brush_scrape_and_legacy_ignition_wav_fallback_parity() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("audio.dat").is_file() {
            let dat_bytes = std::fs::read(root.join("audio.dat")).ok();
            let dat_arc = dat_bytes
                .as_deref()
                .and_then(|b| DatArchive::parse(b).ok());
            let dat_ref = dat_bytes
                .as_deref()
                .zip(dat_arc.as_ref());
            let (amb, _, _, _) = load_ambient_clips(&root, dat_ref, None);
            assert_eq!(
                amb.offroad_brush.len(),
                7,
                "RBR!0x004ace10 must load all 7 Audio/Impact/Offroad/01..07.wav clips"
            );
            assert!(
                amb.ignition_starter.is_some(),
                "RBR!0x004ad090 must load Audio/Cars/Effects/ignition.wav"
            );
        }

        // 1. Off-road brush scrape (`0x004ace10`): silent on-road and below 5 km/h; active >= 5 km/h
        //    off-road and attenuated cleanly beyond maxDist (11 m interior / 20 m exterior).
        let tone = Arc::new(AudioClip::synth_chime(48_000, &[660.0], 0.25));
        let eng = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
        let mut mixer = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None])
            .with_ambient_clips(AmbientAudioClips {
                offroad_brush: vec![Arc::clone(&tone); 7],
                ignition_starter: Some(Arc::clone(&tone)),
                ..AmbientAudioClips::default()
            });
        mixer.prepare(48_000.0);
        let peak_of = |m: &mut MixerState, p: AudioVehicleParams, frames: usize| -> f32 {
            m.set_params(p);
            let mut buf = vec![0.0f32; frames * 2];
            m.mix_interleaved(&mut buf, 2);
            buf.iter().copied().fold(0.0f32, |a, s| a.max(s.abs()))
        };
        let base_quiet = AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            wind_ambient: 0.0,
            master_volume: 1.0,
            ..AudioVehicleParams::default()
        };
        // Below 5 km/h (1.0 m/s = 3.6 km/h) -> silent.
        assert_eq!(
            peak_of(
                &mut mixer,
                AudioVehicleParams {
                    all_wheels_offroad: true,
                    speed_mps: 1.0,
                    camera_distance_m: 4.0,
                    ..base_quiet
                },
                4096,
            ),
            0.0,
            "off-road brush scrape must stay silent below 5.0 km/h"
        );
        // At 10 m/s (36 km/h) off-road within 10 m -> fires within 10/36 = 0.28 s.
        let p_active = peak_of(
            &mut mixer,
            AudioVehicleParams {
                all_wheels_offroad: true,
                speed_mps: 10.0,
                camera_distance_m: 4.0,
                ..base_quiet
            },
            20_000,
        );
        assert!(p_active > 0.05, "off-road brush scrape must fire >= 5 km/h (peak={p_active})");
        // Reset & verify > 20 m exterior cutoff (`maxDist = 20.0`).
        mixer.reset_stage_state();
        assert_eq!(
            peak_of(
                &mut mixer,
                AudioVehicleParams {
                    all_wheels_offroad: true,
                    speed_mps: 10.0,
                    camera_distance_m: 25.0,
                    interior_view: false,
                    ..base_quiet
                },
                20_000,
            ),
            0.0,
            "off-road brush scrape must cut off beyond exterior maxDist=20 m"
        );

        // 2. Legacy `CAR::IGNITION` WAV fallback (`0x004ad090` + NGP `0x4ad199` maxDist=10 m):
        mixer.reset_stage_state();
        let ign_near = peak_of(
            &mut mixer,
            AudioVehicleParams {
                starter_active: true,
                camera_distance_m: 1.0,
                interior_view: false,
                ..base_quiet
            },
            4096,
        );
        assert!(
            ign_near > 0.05,
            "legacy CAR::IGNITION WAV must sound while starter_active=true (peak={ign_near})"
        );
        mixer.reset_stage_state();
        let ign_far = peak_of(
            &mut mixer,
            AudioVehicleParams {
                starter_active: true,
                camera_distance_m: 15.0,
                interior_view: false,
                ..base_quiet
            },
            4096,
        );
        assert_eq!(
            ign_far, 0.0,
            "legacy CAR::IGNITION WAV must cut off at maxDist=10 m per NGP 0x4ad199"
        );

        // 3. Audit E (`E2-M1`, `E2-M2`): exact 80-entry retail `0x004d5fa0` material table
        //    (Water_Surface=157 is ON-road; Dirt_*=133, Snowwall=62, Bendable=201 are OFF-road)
        //    and `audio.ini [AMP::SOUNDS]` `offtrack` / `ignition` volume scalar routing.
        assert!(!is_offroad_material_id(157, SurfaceType::RoughOrUndefined));
        assert!(!is_offroad_material_id(1, SurfaceType::Tarmac));
        assert!(is_offroad_material_id(133, SurfaceType::Gravel));
        assert!(is_offroad_material_id(62, SurfaceType::Snow));
        assert!(is_offroad_material_id(201, SurfaceType::RoughOrUndefined));
        let mut zero_cfg = rbr_formats::ini::AudioIniConfig::default();
        zero_cfg.amp.offtrack = 0.0;
        zero_cfg.amp.ignition = 0.0;
        zero_cfg.amp.engine = 1.0;
        let mut zero_mixer = mixer.with_audio_ini(&zero_cfg, None);
        zero_mixer.reset_stage_state();
        assert_eq!(
            peak_of(
                &mut zero_mixer,
                AudioVehicleParams {
                    all_wheels_offroad: true,
                    speed_mps: 10.0,
                    camera_distance_m: 4.0,
                    ..base_quiet
                },
                20_000,
            ),
            0.0,
            "amp.offtrack == 0.0 must silence off-road brush scrape"
        );
        zero_mixer.reset_stage_state();
        assert_eq!(
            peak_of(
                &mut zero_mixer,
                AudioVehicleParams {
                    starter_active: true,
                    camera_distance_m: 1.0,
                    interior_view: false,
                    ..base_quiet
                },
                4096,
            ),
            0.0,
            "amp.ignition == 0.0 must silence legacy CAR::IGNITION even when amp.engine == 1.0"
        );
    }

    #[test]
    fn stage1b1_m5_spectator_siren_muted_in_interior_view() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if !root.join("audio.dat").is_file() {
            return;
        }
        let mut ae = AudioEngine::new(&root, "XSARA", true);
        ae.last_interior_view = true;
        ae.trigger_spectator_siren();
        assert_eq!(
            ae.pending_command_count(),
            0,
            "M5: RBR!0x004d5bf0 must suppress spectator siren when bInsideCar (last_interior_view) is true"
        );
        ae.last_interior_view = false;
        ae.trigger_spectator_siren();
        assert_eq!(
            ae.pending_command_count(),
            1,
            "M5: exterior view must allow spectator siren one-shot"
        );
    }

    #[test]
    fn stage1b1_l2a_ranged_impact_topcap_and_unity_pitch() {
        // Retail `RBR!0x004b2ed0..0x004b2ff6`: overflow index top-caps to `len - 1 - (jitter % 3)`
        // (varying across clips 17..=19 instead of pinning at 19), and `0x004b2fe3` sets pitch `1.0f`.
        assert_eq!(AudioEngine::ranged_impact_index(9999.0, 0, 20), Some(19));
        assert_eq!(
            AudioEngine::ranged_impact_index(9999.0, 1, 20),
            Some(18),
            "L2a: overflow with jitter=1 must select len - 1 - 1 = 18"
        );
        assert_eq!(
            AudioEngine::ranged_impact_index(9999.0, 2, 20),
            Some(17),
            "L2a: overflow with jitter=2 must select len - 1 - 2 = 17"
        );
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("audio.dat").is_file() {
            let mut ae = AudioEngine::new(&root, "XSARA", true);
            ae.last_interior_view = false;
            for _ in 0..3 {
                ae.trigger_impact(0.95, ImpactAudioKind::HardWall, 0.0);
            }
            for (_seq, cmd) in ae.mailbox.inner.lock().unwrap().queue.drain(..) {
                if let AudioCommand::PlayOneShot {
                    pitch,
                    distance_bus: DistanceBus::ImpactRanged,
                    ..
                } = cmd
                {
                    assert!(
                        (pitch - 1.0).abs() < 1e-6,
                        "L2a: RBR!0x004b2fe3 plays [IMPACT::RANGED] at fixed pitch 1.0, got {pitch}"
                    );
                }
            }
        }
    }

    #[test]
    fn stage1d_b3_car_sfx_acoustics_rain_replay_duck_and_music_banner() {
        let tone_clip = |freq: f32, dur_samples: usize| -> Arc<AudioClip> {
            Arc::new(AudioClip {
                sample_rate: 48_000,
                samples: (0..dur_samples)
                    .map(|i| (i as f32 * freq * std::f32::consts::TAU / 48_000.0).sin() * 0.6)
                    .collect(),
            })
        };
        let stereo_tone = |freq: f32| -> Arc<StereoAudioClip> {
            Arc::new(StereoAudioClip {
                sample_rate: 48_000,
                frames: (0..4800)
                    .map(|i| {
                        let s = (i as f32 * freq * std::f32::consts::TAU / 48_000.0).sin() * 0.6;
                        [s, s]
                    })
                    .collect(),
            })
        };
        let rms = |pcm: &[f32]| -> f32 {
            let sum: f32 = pcm.iter().map(|s| s * s).sum();
            (sum / pcm.len().max(1) as f32).sqrt()
        };

        // 1. Shipped `out/rbr_game/audio.dat` corpus: verify all Bundle 3 pools load cleanly
        //    and `Replay` mode exposes Warthog `"INFO"` track metadata + monotonic generation.
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        if root.join("audio.dat").is_file() {
            let mut ae = AudioEngine::new(&root, "XSARA", true);
            let (pops, squeeks, glass, shatter, has_fire) = ae.loaded_bundle3_sfx_counts();
            assert_eq!(pops, 11, "[CAR::EXHAUST] must load all 11 pop1..11 WAVs");
            assert_eq!(squeeks, 18, "[CAR::SQUEEKS] must load all 18 SuspSqee WAVs");
            assert!(glass >= 2, "[IMPACT::GLASS] must load >= 2 WAVs, got {glass}");
            assert!(shatter >= 2, "[IMPACT::SHATTER] must load >= 2 WAVs, got {shatter}");
            assert!(has_fire, "[CAR::EFFECTS] Effect1 Fire.wav must load");
            assert_eq!(ae.replay_track_generation(), 0);
            assert!(ae.active_replay_track_metadata().is_none());
            ae.set_music_mode(MusicMode::Replay);
            assert_eq!(ae.replay_track_generation(), 1);
            let meta = ae.active_replay_track_metadata().expect("replay metadata");
            assert!(
                meta.song.is_some() && meta.artist.is_some(),
                "shipped Replay track must carry Warthog INFO song & artist: {meta:?}"
            );

            // Verify interior-only squeek fires at exact half-speed pitch 0.5 (`RBR!0x004d7700`).
            ae.last_interior_view = false;
            assert!(!ae.trigger_suspension_squeek(0.0));
            ae.last_interior_view = true;
            assert!(ae.trigger_suspension_squeek(-0.5));
            let mut saw_half_pitch = false;
            for (_seq, cmd) in ae.mailbox.inner.lock().unwrap().queue.drain(..) {
                if let AudioCommand::PlayOneShot { pitch, .. } = cmd
                    && (pitch - 0.5).abs() < 1e-6
                {
                    saw_half_pitch = true;
                }
            }
            assert!(saw_half_pitch, "RBR!0x004d7700 squeek must play at pitch 0.5");

            // Verify open/dangling door (`panel_state == 1`, NOT only detached `== 2`) sets `door_detached_l`!
            let mut veh = VehicleState::default();
            veh.damage.panel_state[rbr_formats::sgc::SgcDetachablePanelKind::DoorLeft.index()] = 1;
            ae.update_vehicle(&veh, &CarInputs::default(), SurfaceType::Tarmac, true);
            let (loaded, _) = ae.shared_params.load_with_gen();
            assert!(
                loaded.door_detached_l && !loaded.door_detached_r,
                "panel_state == 1 (open/dangling door) must trigger cabin acoustic bleed"
            );
        }

        // 2. Direct RT MixerState verification of cooler.wav (1..5 m), broken driveshaft clicks
        //    (`|omega| > 10`), interior-only dogring rattle, 11-event exhaust pop sequencer +
        //    RPM-rise cancellation, and Replay proximity music/ambient ducking (`RBR!0x004d4980`).
        let mut mixer = MixerState::new(
            48_000.0,
            EngineSynth::load_for_car(Path::new("/nonexistent_rbr"), "synthetic"),
            [None, None, None],
            [None, None, None],
        )
        .with_ambient_clips(AmbientAudioClips {
            cooler_steam: Some(tone_clip(900.0, 2048)),
            driveshaft_clicks: vec![tone_clip(520.0, 1024)],
            dogring_rattle: vec![tone_clip(780.0, 1024)],
            exhaust_pops_new: vec![tone_clip(340.0, 1024); 11],
            wind: Some(tone_clip(240.0, 2048)),
            music_frontend_stereo: Some(stereo_tone(440.0)),
            music_replay_tracks: vec![stereo_tone(440.0)],
            ..AmbientAudioClips::default()
        });
        mixer.prepare(48_000.0);

        let quiet_base = AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            speed_mps: 0.0,
            master_volume: 1.0,
            wind_ambient: 0.0,
            crowd_level: 0.0,
            rain_intensity: 0.0,
            music_mode: MusicMode::Off,
            ..AudioVehicleParams::default()
        };

        // 2a. Radiator steam loop (`cooler.wav`): audible at 1 m when leak >= 0.004, silent at 8 m.
        mixer.set_params(AudioVehicleParams {
            camera_distance_m: 1.0,
            interior_view: false,
            ..quiet_base
        });
        mixer.car_extras = CarAudioExtras {
            radiator_leak_01: 0.8,
            ..CarAudioExtras::default()
        };
        let mut buf = vec![0.0f32; 4800 * 2];
        mixer.mix_interleaved(&mut buf, 2);
        let cooler_near = rms(&buf);
        assert!(cooler_near > 0.02, "cooler.wav must sound at 1 m (rms={cooler_near})");

        mixer.set_params(AudioVehicleParams {
            camera_distance_m: 8.0,
            interior_view: false,
            ..quiet_base
        });
        for _ in 0..4 {
            mixer.mix_interleaved(&mut buf, 2);
        }
        let cooler_far = rms(&buf);
        assert!(
            cooler_far < 1e-4,
            "cooler.wav must attenuate to 0 beyond NGP MaxDist=5 m (rms={cooler_far})"
        );

        // 2b. Broken driveshaft clicks (`RBR!0x004d7590`): silent at `omega = 8`, fires at `omega = 30`.
        mixer.reset_stage_state();
        mixer.set_params(AudioVehicleParams {
            camera_distance_m: 1.0,
            interior_view: false,
            ..quiet_base
        });
        mixer.car_extras = CarAudioExtras {
            wheel_broken_omega: [8.0, 0.0, 0.0, 0.0],
            ..CarAudioExtras::default()
        };
        let mut ds_buf = vec![0.0f32; 16_000 * 2];
        mixer.mix_interleaved(&mut ds_buf, 2);
        assert_eq!(rms(&ds_buf), 0.0, "driveshaft click must stay silent for |omega| <= 10");

        mixer.car_extras.wheel_broken_omega[0] = 30.0;
        mixer.mix_interleaved(&mut ds_buf, 2);
        assert!(
            rms(&ds_buf) > 0.02,
            "broken driveshaft click must fire for |omega| > 10 (rms={})",
            rms(&ds_buf)
        );

        // 2c. Damaged gearbox dogring rattle (`RBR!0x004d3510`): interior-only!
        mixer.reset_stage_state();
        mixer.car_extras = CarAudioExtras {
            dogring_rattle_freq_hz: 15.0,
            dogring_rattle_vol: 0.9,
            ..CarAudioExtras::default()
        };
        mixer.set_params(AudioVehicleParams {
            interior_view: false,
            ..quiet_base
        });
        mixer.mix_interleaved(&mut ds_buf, 2);
        assert_eq!(rms(&ds_buf), 0.0, "dogring rattle must be silent outside cabin");
        mixer.set_params(AudioVehicleParams {
            interior_view: true,
            ..quiet_base
        });
        mixer.mix_interleaved(&mut ds_buf, 2);
        assert!(
            rms(&ds_buf) > 0.02,
            "dogring rattle must sound inside cabin (rms={})",
            rms(&ds_buf)
        );

        // 2d. 11-event `[CAR%d::EXHAUSTNEW]` pop sequencer + RPM-rise cancellation (`0x004b086f`).
        mixer.reset_stage_state();
        mixer.car_extras = CarAudioExtras::default();
        mixer.set_params(AudioVehicleParams {
            engine_rpm: 4500.0,
            engine_running: false,
            camera_distance_m: 4.0,
            interior_view: false,
            ..quiet_base
        });
        mixer.trigger_exhaust_pop_sequence(0);
        let mut seq_buf = vec![0.0f32; 4800 * 2];
        mixer.mix_interleaved(&mut seq_buf, 2);
        assert!(
            rms(&seq_buf) > 0.01,
            "exhaust pop sequencer must emit audio on trigger (rms={})",
            rms(&seq_buf)
        );
        // Rising RPM immediately aborts active sequence.
        mixer.set_params(AudioVehicleParams {
            engine_rpm: 5200.0,
            engine_running: false,
            camera_distance_m: 4.0,
            interior_view: false,
            ..quiet_base
        });
        let mut drain_buf = vec![0.0f32; 8192 * 2];
        mixer.mix_interleaved(&mut drain_buf, 2);
        mixer.mix_interleaved(&mut seq_buf, 2);
        assert!(
            rms(&seq_buf) < 1e-4,
            "rising RPM must cancel exhaust pop sequence (rms={})",
            rms(&seq_buf)
        );

        // 2e. Replay proximity ducking (`RBR!0x004d4980`): `d = 10 m` ducks Replay music to 0.5 floor
        //     vs `d = 150 m` (1.0), while Frontend music stays unducked at `d = 10 m`.
        mixer.reset_stage_state();
        mixer.set_params(AudioVehicleParams {
            music_mode: MusicMode::Replay,
            camera_distance_m: 150.0,
            interior_view: false,
            ..quiet_base
        });
        let mut m_buf = vec![0.0f32; 9600 * 2];
        for _ in 0..8 {
            mixer.mix_interleaved(&mut m_buf, 2);
        }
        let rp_far = rms(&m_buf);

        mixer.set_params(AudioVehicleParams {
            music_mode: MusicMode::Replay,
            camera_distance_m: 10.0,
            interior_view: false,
            ..quiet_base
        });
        for _ in 0..6 {
            mixer.mix_interleaved(&mut m_buf, 2);
        }
        let rp_near = rms(&m_buf);
        let duck_ratio = rp_near / rp_far.max(1e-6);
        assert!(
            (duck_ratio - 0.5).abs() < 0.03,
            "Replay music at d=10 m must duck to 0.5x floor (near={rp_near:.4}, far={rp_far:.4}, ratio={duck_ratio:.3})"
        );
        // Also verify unpaused Replay ambient ducking (`in_replay=true, music_mode=Off, tv_cam_active=false`)
        // ducks wind ambient at `d = 10 m` (`0.1x`) vs `d = 150 m` (`1.0x`) (`A3-R4-BLK-1`).
        mixer.reset_stage_state();
        let amb_base = AudioVehicleParams {
            in_replay: true,
            music_mode: MusicMode::Off,
            tv_cam_active: false,
            wind_ambient: 1.0,
            interior_view: false,
            ..quiet_base
        };
        mixer.set_params(AudioVehicleParams {
            camera_distance_m: 150.0,
            ..amb_base
        });
        for _ in 0..8 {
            mixer.mix_interleaved(&mut m_buf, 2);
        }
        let amb_far = rms(&m_buf);
        mixer.set_params(AudioVehicleParams {
            camera_distance_m: 10.0,
            ..amb_base
        });
        for _ in 0..8 {
            mixer.mix_interleaved(&mut m_buf, 2);
        }
        let amb_near = rms(&m_buf);
        assert!(
            amb_far > 1e-4 && amb_near < amb_far * 0.25,
            "A3-R4-BLK-1: unpaused replay (in_replay=true, MusicMode::Off) must proximity-duck ambient (near={amb_near:.5}, far={amb_far:.5})"
        );

        // Frontend music must NOT be ducked at d = 10 m.
        mixer.set_params(AudioVehicleParams {
            music_mode: MusicMode::Frontend,
            camera_distance_m: 10.0,
            interior_view: false,
            ..quiet_base
        });
        for _ in 0..8 {
            mixer.mix_interleaved(&mut m_buf, 2);
        }
        let fe_near = rms(&m_buf);
        assert!(
            (fe_near / rp_far.max(1e-6) - 1.0).abs() < 0.03,
            "Frontend music must remain unducked at d=10 m (fe={fe_near:.4}, rp_far={rp_far:.4})"
        );
    }

    #[test]
    fn bundle3_audit_p4_p5_p6_codriver_preview_gearchange_and_effects_bus_routing() {
        let rms = |buf: &[f32]| -> f32 {
            let e: f64 = buf.iter().map(|&s| f64::from(s) * f64::from(s)).sum();
            (e / buf.len().max(1) as f64).sqrt() as f32
        };
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let mut eng = AudioEngine::new(&root, "Cars/XSARA/XSARA.sgc", true);
        // Disable FMOD bank so legacy `Effects.ini` + `.eng` paths are tested directly.
        eng.fmod_oneshots = None;

        // Distinct deterministic clips to prove P-5 selects `gear_changes` over `dogring`.
        let gear_clip = Arc::new(AudioClip::synth_chime(48_000, &[1200.0], 0.12));
        let dog_clip = Arc::new(AudioClip::synth_chime(48_000, &[240.0], 0.12));
        eng.sfx.gear_changes = vec![Arc::clone(&gear_clip)];
        eng.sfx.dogring = vec![Arc::clone(&dog_clip)];
        eng.sfx.codriver_preview_go = Some(Arc::new(AudioClip::synth_chime(48_000, &[880.0], 0.12)));

        // 1. P-4 (`0x004ba690`): CODRV_VOL preview routes to `g_codriver` (NOT `g_effects`)!
        eng.set_vehicle_paused(true);
        eng.set_mixer_gains(AudioMixerGains {
            engine: 0.0,
            tyres: 0.0,
            effects: 0.0,
            codriver: 1.0,
            music: 0.0,
            replay_music: 0.0,
            force_in_car_sound: false,
        });
        eng.play_codriver_vol_preview(false);
        let mut buf = vec![0.0f32; 4096 * 2];
        eng.mix_offline_into(&mut buf, 2);
        let rms_cd_on = rms(&buf);
        assert!(
            rms_cd_on > 0.02,
            "P-4: CODRV_VOL preview must be audible with effects=0.0, codriver=1.0 (rms={rms_cd_on:.5})"
        );

        eng.set_mixer_gains(AudioMixerGains {
            engine: 0.0,
            tyres: 0.0,
            effects: 1.0,
            codriver: 0.0,
            music: 0.0,
            replay_music: 0.0,
            force_in_car_sound: false,
        });
        // Settle mixer gain smoother (`smooth_gain_codriver -> 0.0`) before triggering preview.
        eng.mix_offline_into(&mut buf, 2);
        eng.play_codriver_vol_preview(false);
        buf.fill(0.0);
        eng.mix_offline_into(&mut buf, 2);
        let rms_cd_off = rms(&buf);
        assert!(
            rms_cd_off < 1e-5,
            "P-4: CODRV_VOL preview must be silent with codriver=0.0, effects=1.0 (rms={rms_cd_off:.5})"
        );

        // 2. P-5 (`0x004d34a0`): Legacy GearChanged requires interior view, prefers `gear_changes`,
        //    and routes to `g_effects` (audible with engine=0.0, effects=1.0).
        eng.set_vehicle_paused(false);
        eng.set_mixer_gains(AudioMixerGains {
            engine: 0.0,
            tyres: 0.0,
            effects: 1.0,
            codriver: 0.0,
            music: 0.0,
            replay_music: 0.0,
            force_in_car_sound: false,
        });
        let silent_veh = VehicleState {
            engine_rpm: 0.0,
            ..VehicleState::default()
        };
        let idle_in = CarInputs::default();
        // Exterior view -> baseline ambient only (GearChanged must add zero energy).
        eng.update_vehicle(&silent_veh, &idle_in, SurfaceType::Gravel, false);
        eng.mix_offline_into(&mut buf, 2);
        let rms_ext_base = rms(&buf);
        eng.handle_stage_events(&[StageEvent::GearChanged {
            old_gear: 2,
            new_gear: 3,
        }]);
        buf.fill(0.0);
        eng.mix_offline_into(&mut buf, 2);
        let rms_ext = rms(&buf);
        assert!(
            (rms_ext - rms_ext_base).abs() < 0.002 && rms_ext < 0.005,
            "P-5: legacy GearChanged must be gated off in exterior camera (base={rms_ext_base:.5}, after={rms_ext:.5})"
        );

        // Interior view -> audible on `g_effects` even with `engine=0.0`, and plays `gear_changes` (1200 Hz, NOT 240 Hz dogring).
        eng.update_vehicle(&silent_veh, &idle_in, SurfaceType::Gravel, true);
        eng.handle_stage_events(&[StageEvent::GearChanged {
            old_gear: 3,
            new_gear: 4,
        }]);
        buf.fill(0.0);
        eng.mix_offline_into(&mut buf, 2);
        let rms_int = rms(&buf);
        assert!(
            rms_int > 0.05,
            "P-5: legacy GearChanged in interior must render on g_effects even with engine=0 (rms={rms_int:.5})"
        );
        // Zero-crossing check: 1200 Hz clip has ~5x more zero crossings than 240 Hz dogring!
        let zc = buf
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| c[0])
            .collect::<Vec<_>>()
            .windows(2)
            .filter(|w| (w[0] <= 0.0 && w[1] > 0.0) || (w[0] >= 0.0 && w[1] < 0.0))
            .count();
        assert!(
            zc > 120,
            "P-5: GearChanged must play GearChange1..3 (1200 Hz, zc={zc}) instead of Dogring (240 Hz)"
        );

        // 3. P-6 (`0x01660e10`): ExhaustPop / BlowOffValve / ignition_starter route to `g_effects`,
        //    so with `engine=0.0, effects=1.0` a BlowOffValve event renders clearly.
        eng.sfx.bov = vec![Arc::new(AudioClip::synth_chime(48_000, &[600.0], 0.10))];
        eng.handle_stage_events(&[StageEvent::TurboBlowOff { intensity: 1.0 }]);
        buf.fill(0.0);
        eng.mix_offline_into(&mut buf, 2);
        let rms_bov = rms(&buf);
        assert!(
            rms_bov > 0.01,
            "P-6: BlowOffValve must route to g_effects (0x01660e10), audible with engine=0 (rms={rms_bov:.5})"
        );

        // 4. P-10 (`0x004ae260`): SuspensionHit requires interior view and pans FL (wheel 0) to Left!
        eng.sfx.suspension_hits = vec![Arc::new(AudioClip::synth_chime(48_000, &[400.0], 0.10))];
        eng.update_vehicle(&silent_veh, &idle_in, SurfaceType::Gravel, false);
        for _ in 0..8 {
            buf.fill(0.0);
            eng.mix_offline_into(&mut buf, 2);
        }
        let base_ext_s = rms(&buf);
        eng.handle_stage_events(&[StageEvent::SuspensionHit {
            wheel_idx: 0,
            intensity: 0.9,
        }]);
        buf.fill(0.0);
        eng.mix_offline_into(&mut buf, 2);
        let after_ext_s = rms(&buf);
        assert!(
            (after_ext_s - base_ext_s).abs() < 0.002 && after_ext_s < 0.005,
            "P-10: SuspensionHit must be gated off in exterior view (base={base_ext_s:.5}, after={after_ext_s:.5})"
        );

        eng.update_vehicle(&silent_veh, &idle_in, SurfaceType::Gravel, true);
        eng.handle_stage_events(&[StageEvent::SuspensionHit {
            wheel_idx: 0,
            intensity: 0.9,
        }]);
        buf.fill(0.0);
        eng.mix_offline_into(&mut buf, 2);
        let l_rms = {
            let e: f64 = buf.as_chunks::<2>().0.iter().map(|c| f64::from(c[0]) * f64::from(c[0])).sum();
            (e / (buf.len() / 2) as f64).sqrt() as f32
        };
        let r_rms = {
            let e: f64 = buf.as_chunks::<2>().0.iter().map(|c| f64::from(c[1]) * f64::from(c[1])).sum();
            (e / (buf.len() / 2) as f64).sqrt() as f32
        };
        assert!(
            l_rms > r_rms * 1.2 && l_rms > 0.02,
            "P-10: FL wheel 0 SuspensionHit must pan left in interior view (L={l_rms:.5}, R={r_rms:.5})"
        );
    }

    #[test]
    fn pre_playtest_ax3_1_and_ax3_6_config_negotiation_i32_and_ci_paths() {
        #[cfg(not(target_os = "linux"))]
        {
            // AX3-1: HDMI/DP/USB DAC offering [48k..192k] S32_LE + mono 44.1k must select stereo 48k I32
            // instead of cpal default_output_config()'s 192k max_sample_rate().
            let ranges = vec![
                cpal::SupportedStreamConfigRange::new(
                    1,
                    44_100,
                    44_100,
                    cpal::SupportedBufferSize::Unknown,
                    SampleFormat::F32,
                ),
                cpal::SupportedStreamConfigRange::new(
                    2,
                    48_000,
                    192_000,
                    cpal::SupportedBufferSize::Unknown,
                    SampleFormat::I32,
                ),
                cpal::SupportedStreamConfigRange::new(
                    8,
                    48_000,
                    192_000,
                    cpal::SupportedBufferSize::Unknown,
                    SampleFormat::F32,
                ),
            ];
            let picked = choose_best_output_config(ranges).expect("supported stereo I32 config");
            assert_eq!(picked.channels(), 2);
            assert_eq!(picked.sample_rate(), 48_000);
            assert_eq!(picked.sample_format(), SampleFormat::I32);
        }

        // Pure-Rust Linux audio config & zero-alloc Float32Le byte mixer invariants.
        assert_eq!(linux_audio::choose_linux_sample_rate(Some(48_000)), 48_000);
        assert_eq!(linux_audio::choose_linux_sample_rate(Some(44_100)), 44_100);
        assert_eq!(linux_audio::choose_linux_sample_rate(Some(384_000)), 48_000);
        assert_eq!(linux_audio::choose_linux_sample_rate(None), 48_000);
        let (tlen, minreq) = linux_audio::pulse_buffer_bytes(48_000, 2, 4);
        assert_eq!(tlen % 8, 0);
        assert_eq!(minreq % 8, 0);
        assert!(minreq > 0 && minreq < tlen);

        // Zero-alloc I32 conversion clamps finite/non-finite samples cleanly.
        assert_eq!(f32_to_i32(0.0), 0);
        assert_eq!(f32_to_i32(f32::NAN), 0);
        assert_eq!(f32_to_i32(1.0), i32::MAX);
        assert_eq!(f32_to_i32(-1.0), -i32::MAX);
        let make_mixer = || {
            let engine = EngineSynth::from_eng(
                "i32_test".to_string(),
                &rbr_formats::eng::EngSound {
                    version: 0x100,
                    parts: Vec::new(),
                    trailing_curve_a: Vec::new(),
                    trailing_curve_b: Vec::new(),
                },
                None,
            );
            let mut m = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
            m.play_ui_one_shot(
                Arc::new(AudioClip::synth_chime(48_000, &[440.0], 0.1)),
                0.8,
                1.0,
            );
            m
        };
        let mut mixer_f32 = make_mixer();
        let mut mixer_i32 = make_mixer();
        let mut f32_buf = [0.0f32; 64];
        let mut i32_buf = [1234i32; 64];
        mixer_f32.mix_interleaved(&mut f32_buf, 2);
        mix_into_i32_zero_alloc(&mut mixer_i32, &mut i32_buf, 2);
        assert!(
            i32_buf.iter().any(|&v| v.abs() > 1_000_000),
            "active chime must emit full-scale I32 PCM"
        );
        for (i, (&f, &q)) in f32_buf.iter().zip(i32_buf.iter()).enumerate() {
            assert_eq!(q, f32_to_i32(f), "I32 sample mismatch at index {i}");
        }
        let mut mixer_bytes = make_mixer();
        let mut le_bytes = [0xAAu8; 64 * 4 + 3];
        mix_into_f32_le_bytes_zero_alloc(&mut mixer_bytes, &mut le_bytes, 2);
        for (i, &f) in f32_buf.iter().enumerate() {
            let decoded = f32::from_le_bytes(le_bytes[i * 4..i * 4 + 4].try_into().unwrap());
            assert_eq!(decoded.to_bits(), f.to_bits(), "Float32Le byte mismatch at {i}");
        }
        assert_eq!(&le_bytes[64 * 4..], &[0, 0, 0]);

        // AX3-6: resolve_existing_ci handles mixed-case relative subpaths cleanly.
        let tmp = std::env::temp_dir().join(format!("rbr_audio_ci_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(tmp.join("Audio/Cars/Effects/Bang")).unwrap();
        let wav = tmp.join("Audio/Cars/Effects/Bang/01.wav");
        std::fs::write(&wav, b"RIFF").unwrap();
        let found = resolve_existing_ci(&tmp.join("audio/cars/effects/bang/01.WAV"));
        assert!(found.is_file(), "CI path resolution must locate {found:?}");
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn host_fallback_tries_pipewire_then_pulseaudio_then_alsa_without_losing_mixer() {
        let engine = EngineSynth::from_eng(
            "host_fallback_test".to_string(),
            &rbr_formats::eng::EngSound {
                version: 0x100,
                parts: Vec::new(),
                trailing_curve_a: Vec::new(),
                trailing_curve_b: Vec::new(),
            },
            None,
        );
        let mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
        let mut attempted: Vec<&'static str> = Vec::new();
        let (chosen_host, sr) =
            open_stream_across_hosts(["pipewire", "pulseaudio", "alsa"], mixer, |host, m| {
                attempted.push(host);
                if host == "alsa" {
                    Ok((host, 48_000))
                } else {
                    Err((AudioError::Device(format!("{host} unavailable")), Box::new(m)))
                }
            })
            .unwrap_or_else(|(e, _)| panic!("fallback host must succeed after primary hosts fail: {e}"));
        assert_eq!(attempted, vec!["pipewire", "pulseaudio", "alsa"]);
        assert_eq!(chosen_host, "alsa");
        assert_eq!(sr, 48_000);
    }

    #[test]
    fn outer_r1_a3_ingame_ini_sounddef_volume_mutes_glass_and_scales_buses() {
        // A3-O1-3 (`STAGE-B-S6-5`): `Audio/Ingame.ini` `[SOUNDDEF::GLASS]` / `[SOUNDDEF::SHATTER]`
        // carry `Volume = 0.0` in shipped retail `audio.dat`, which must mute them while keeping
        // `[SOUNDDEF::RANGED]` (`Volume = 1.0`) audible and scaling custom `Volume` values cleanly.
        let ini_src = "\
[SOUNDDEF::GLASS]
Volume = 0.0
MinDistance = 10.0
MaxDistance = 30.0
OutsideVolume = 0.0

[SOUNDDEF::SHATTER]
Volume = 0.0
MinDistance = 10.0
MaxDistance = 50.0
OutsideVolume = 0.0

[SOUNDDEF::RANGED]
Volume = 0.5
MinDistance = 3.0
MaxDistance = 100.0
OutsideVolume = 0.0
";
        let defs = rbr_formats::ini::IngameSoundDefs::from_ini(
            &rbr_formats::ini::IniDoc::parse_str(ini_src),
        );

        let make_eng = || {
            let mut eng = AudioEngine::new(Path::new(""), "", true);
            eng.set_mixer_gains(AudioMixerGains {
                engine: 0.0,
                tyres: 0.0,
                effects: 1.0,
                codriver: 0.0,
                music: 0.0,
                replay_music: 0.0,
                force_in_car_sound: false,
            });
            // Settle engine/tyres smoothers to 0 before triggering impact one-shots.
            let _ = eng.mix_offline(4096);
            let tone = Arc::new(AudioClip {
                sample_rate: 48_000,
                samples: (0..2400).map(|i| ((i as f32) * 0.15).sin() * 0.5).collect(),
            });
            eng.sfx.impacts_glass = vec![Arc::clone(&tone)];
            eng.sfx.impacts_shatter = vec![Arc::clone(&tone)];
            eng.sfx.impacts_ranged = vec![tone];
            eng
        };

        let mut eng_muted_glass = make_eng();
        if let Some(m) = eng_muted_glass.headless_mixer.as_ref() {
            m.lock().unwrap().set_ingame_sound_defs(&defs);
        }
        assert!(eng_muted_glass.trigger_glass_crack(0.0));
        assert!(eng_muted_glass.trigger_glass_shatter(0.0));
        let glass_buf = eng_muted_glass.mix_offline(1024);
        let glass_peak = glass_buf.iter().map(|s| s.abs()).fold(0.0f32, f32::max);
        assert_eq!(
            glass_peak, 0.0,
            "A3-O1-3: GLASS/SHATTER with Ingame.ini Volume=0.0 must output silence (got peak={glass_peak})"
        );

        // Compare RANGED impact at Volume=1.0 (default) vs Volume=0.5 (custom Ingame.ini override).
        let mut eng_full = make_eng();
        eng_full.trigger_impact(0.8, ImpactAudioKind::HardWall, 0.0);
        let peak_full = eng_full
            .mix_offline(1024)
            .iter()
            .map(|s| s.abs())
            .fold(0.0f32, f32::max);

        let mut eng_half = make_eng();
        if let Some(m) = eng_half.headless_mixer.as_ref() {
            m.lock().unwrap().set_ingame_sound_defs(&defs);
        }
        eng_half.trigger_impact(0.8, ImpactAudioKind::HardWall, 0.0);
        let peak_half = eng_half
            .mix_offline(1024)
            .iter()
            .map(|s| s.abs())
            .fold(0.0f32, f32::max);

        assert!(peak_full > 0.05, "RANGED impact at Volume=1.0 must be audible");
        assert!(
            ((peak_half / peak_full) - 0.5).abs() < 0.05,
            "RANGED impact at Volume=0.5 must scale amplitude by 0.5x (full={peak_full:.4}, half={peak_half:.4})"
        );
    }

    #[test]
    fn outer_r2_a3_audio_engine_fmod_boost_live_and_replay() {
        let mut eng = AudioEngine::new(Path::new("/nonexistent"), "test", true);
        // 1. Live `update_vehicle_spatial`: turbo idle (101_300 Pa -> ~0.3333), turbo peak (303_900 Pa -> 1.0), NA -> 0.0.
        let mut st = VehicleState {
            has_turbo: true,
            intake_pressure_pa: 101_300.0,
            engine_rpm: 1500.0,
            ..Default::default()
        };
        let inp = CarInputs::default();
        eng.update_vehicle_spatial(&st, &inp, [SurfaceType::Tarmac; 4], true, 0.0, 0.0, 0.0, [0.0; 4]);
        let p_idle = eng.shared_params.load_with_gen().0;
        assert!(
            p_idle.has_fmod_boost && (p_idle.fmod_boost_norm - (1.0 / 3.0)).abs() < 1e-4,
            "A3-O2-2: turbo idle must publish fmod_boost_norm ≈ 0.3333, got {} (has={})",
            p_idle.fmod_boost_norm,
            p_idle.has_fmod_boost
        );
        st.intake_pressure_pa = 303_900.0;
        eng.update_vehicle_spatial(&st, &inp, [SurfaceType::Tarmac; 4], true, 0.0, 0.0, 0.0, [0.0; 4]);
        let p_full = eng.shared_params.load_with_gen().0;
        assert!((p_full.fmod_boost_norm - 1.0).abs() < 1e-4);
        st.has_turbo = false;
        eng.update_vehicle_spatial(&st, &inp, [SurfaceType::Tarmac; 4], true, 0.0, 0.0, 0.0, [0.0; 4]);
        let p_na = eng.shared_params.load_with_gen().0;
        assert!(p_na.has_fmod_boost && p_na.fmod_boost_norm.abs() < 1e-6, "NA car must publish 0.0 fmod_boost_norm");

        // 2. Replay `update_replay_frame`: turbo idle -> ~0.3333, NA -> 0.0.
        let rf_turbo = ReplayAudioFrame {
            engine_rpm: 1500.0,
            has_turbo: true,
            ..Default::default()
        };
        eng.update_replay_frame(&rf_turbo);
        let rp_turbo = eng.shared_params.load_with_gen().0;
        assert!(
            rp_turbo.has_fmod_boost && (rp_turbo.fmod_boost_norm - (1.0 / 3.0)).abs() < 1e-4,
            "A3-O2-2: replay turbo idle must publish ~0.3333, got {}",
            rp_turbo.fmod_boost_norm
        );
        let rf_na = ReplayAudioFrame {
            engine_rpm: 6500.0,
            throttle: 1.0,
            has_turbo: false,
            ..Default::default()
        };
        eng.update_replay_frame(&rf_na);
        let rp_na = eng.shared_params.load_with_gen().0;
        assert!(rp_na.has_fmod_boost && rp_na.fmod_boost_norm.abs() < 1e-6);
    }

    #[test]
    fn outer_r4_a3_dogring_popout_cam_scale_no_chimes_fmod_battery_speed_doppler_and_nan_gains() {
        // A3-O4-1: dogring rattle fires ONLY when `gear_popout_rattle_rads > 0.0` (never merely
        // from damaged gearbox while in gear), with volume = `gearbox_health` (not `1 - health`).
        let mut eng = AudioEngine::new(Path::new("/nonexistent_rbr"), "synthetic", true);
        let mut st = VehicleState {
            gearbox_health: 0.4,
            speed_kmh: 90.0,
            gear_popout_rattle_rads: 0.0,
            ..Default::default()
        };
        let inp = CarInputs::default();
        eng.update_vehicle_spatial(&st, &inp, [SurfaceType::Tarmac; 4], true, 0.0, 0.0, 0.0, [0.0; 4]);
        let ex_in_gear = eng.shared_params.load_car_extras();
        assert_eq!(ex_in_gear.dogring_rattle_freq_hz, 0.0);
        assert_eq!(ex_in_gear.dogring_rattle_vol, 0.0);
        st.gear_popout_rattle_rads = 120.0;
        eng.update_vehicle_spatial(&st, &inp, [SurfaceType::Tarmac; 4], true, 0.0, 0.0, 0.0, [0.0; 4]);
        let ex_pop = eng.shared_params.load_car_extras();
        assert!((ex_pop.dogring_rattle_freq_hz - (120.0 * std::f32::consts::FRAC_1_PI * 0.25)).abs() < 1e-4);
        assert!((ex_pop.dogring_rattle_vol - 0.4).abs() < 1e-5);

        // A3-O4-3: FMOD `"speed"` alias removed; `"car_speed"` intact.
        let evp = fmod_synth::FmodEvalParams {
            car_speed_kmh: 95.0,
            ..Default::default()
        };
        assert_eq!(evp.get("car_speed"), 95.0);
        assert_eq!(evp.get("speed"), 0.0);

        // A3a-O5-1 (`RBR!0x004b0e42..0x004b0ebe -> 0x004ac8c0` `[esi+0x1d8]`):
        // cameras `0..=8` (Interior, Chase, TV, FreeFly, Heli) use `1.0`, cameras `>= 9` use `0.8`.
        let p_int = AudioVehicleParams {
            interior_view: true,
            ..Default::default()
        };
        let p_drive = AudioVehicleParams {
            interior_view: false,
            engine_cam_scale: 1.0,
            ..Default::default()
        };
        let p_ext9 = AudioVehicleParams {
            interior_view: false,
            engine_cam_scale: 0.8,
            ..Default::default()
        };
        assert!((mixer::retail_engine_cam_scale(&p_int) - 1.0).abs() < 1e-6);
        assert!((mixer::retail_engine_cam_scale(&p_drive) - 1.0).abs() < 1e-6);
        assert!((mixer::retail_engine_cam_scale(&p_ext9) - 0.8).abs() < 1e-6);

        // A3-R4-BLK-1 + parked replay leads:
        // - `update_replay_frame` sets `in_replay = true` (even when `music_mode == Off`) and
        //   preserves negative reverse `wheel_speeds_kmh` via `.abs()`.
        // - `handle_stage_events` suppresses `DamageSpeech`, `IncidentSpeech`, and `ImpactReaction`
        //   while `last_in_replay == true` even when `music_mode == MusicMode::Off`.
        // - `reset_stage_audio()` and `update_vehicle_spatial` clear `in_replay = false`.
        let dummy_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.5; 256],
        });
        eng.sfx.damage_speech[0] = Some(Arc::clone(&dummy_clip));
        eng.sfx.incident_sendheli = Some(Arc::clone(&dummy_clip));
        eng.sfx.impact_speech = vec![Arc::clone(&dummy_clip)];
        eng.set_music_mode(MusicMode::Off);
        eng.update_replay_frame(&ReplayAudioFrame {
            engine_rpm: 2000.0,
            camera_distance_m: 80.0,
            interior_view: true,
            paused: false,
            wheel_speeds_kmh: [-10.0, -20.0, -30.0, -40.0],
            ..Default::default()
        });
        let rp_loaded = eng.shared_params.load_with_gen().0;
        assert!(
            rp_loaded.in_replay,
            "A3-R4-BLK-1: update_replay_frame must set in_replay=true even when MusicMode::Off"
        );
        assert_eq!(
            rp_loaded.wheel_speeds_kmh,
            [10.0, 20.0, 30.0, 40.0],
            "update_replay_frame must take .abs() on negative reverse wheel_speeds_kmh"
        );
        {
            let mut q = eng.mailbox.inner.lock().unwrap();
            q.queue.clear();
        }
        eng.handle_stage_events(&[
            StageEvent::DamageSpeech(rbr_gameplay::DamageSpeechKind::BatteryFlat),
            StageEvent::IncidentSpeech(rbr_gameplay::IncidentSpeechKind::SendHeli),
            StageEvent::ImpactReaction { intensity: 1.0 },
        ]);
        assert!(
            eng.mailbox.inner.lock().unwrap().queue.is_empty(),
            "handle_stage_events must suppress Damage/Incident/Impact speech while in_replay=true even with MusicMode::Off"
        );
        // `reset_stage_audio()` clears BOTH `shared_params.in_replay` AND `last_in_replay` directly
        // from `true -> false`, immediately re-enabling `handle_stage_events` speech!
        eng.reset_stage_audio();
        assert!(
            !eng.shared_params.load_with_gen().0.in_replay && !eng.last_in_replay,
            "reset_stage_audio must clear both shared_params.in_replay and last_in_replay"
        );
        {
            let mut q = eng.mailbox.inner.lock().unwrap();
            q.queue.clear();
        }
        eng.handle_stage_events(&[
            StageEvent::DamageSpeech(rbr_gameplay::DamageSpeechKind::BatteryFlat),
            StageEvent::IncidentSpeech(rbr_gameplay::IncidentSpeechKind::SendHeli),
            StageEvent::ImpactReaction { intensity: 1.0 },
        ]);
        assert_eq!(
            eng.mailbox.inner.lock().unwrap().queue.len(),
            3,
            "reset_stage_audio must clear last_in_replay so Damage/Incident/Impact speech resume immediately"
        );
        // `reset_stage_audio_for_state(&st)` must likewise clear BOTH `shared_params.in_replay`
        // AND `last_in_replay` directly from `true -> false`:
        eng.update_replay_frame(&ReplayAudioFrame {
            engine_rpm: 2000.0,
            interior_view: true,
            paused: false,
            ..Default::default()
        });
        assert!(eng.shared_params.load_with_gen().0.in_replay && eng.last_in_replay);
        eng.reset_stage_audio_for_state(&st);
        assert!(
            !eng.shared_params.load_with_gen().0.in_replay && !eng.last_in_replay,
            "reset_stage_audio_for_state must clear both shared_params.in_replay and last_in_replay"
        );
        {
            let mut q = eng.mailbox.inner.lock().unwrap();
            q.queue.clear();
        }
        eng.handle_stage_events(&[
            StageEvent::DamageSpeech(rbr_gameplay::DamageSpeechKind::BatteryFlat),
            StageEvent::IncidentSpeech(rbr_gameplay::IncidentSpeechKind::SendHeli),
            StageEvent::ImpactReaction { intensity: 1.0 },
        ]);
        assert_eq!(
            eng.mailbox.inner.lock().unwrap().queue.len(),
            3,
            "reset_stage_audio_for_state must clear last_in_replay so Damage/Incident/Impact speech resume immediately"
        );
        // Re-enter replay, then verify `update_vehicle_spatial` clears `in_replay` and restores live speech:
        eng.update_replay_frame(&ReplayAudioFrame {
            engine_rpm: 2000.0,
            interior_view: true,
            paused: false,
            ..Default::default()
        });
        assert!(eng.shared_params.load_with_gen().0.in_replay && eng.last_in_replay);
        eng.update_vehicle_spatial(&st, &inp, [SurfaceType::Tarmac; 4], true, 80.0, 0.0, 0.0, [0.0; 4]);
        assert!(
            !eng.shared_params.load_with_gen().0.in_replay && !eng.last_in_replay,
            "A3-R4-BLK-1: update_vehicle_spatial must clear in_replay=false"
        );
        {
            let mut q = eng.mailbox.inner.lock().unwrap();
            q.queue.clear();
        }
        eng.handle_stage_events(&[
            StageEvent::DamageSpeech(rbr_gameplay::DamageSpeechKind::BatteryFlat),
            StageEvent::IncidentSpeech(rbr_gameplay::IncidentSpeechKind::SendHeli),
            StageEvent::ImpactReaction { intensity: 1.0 },
        ]);
        assert_eq!(
            eng.mailbox.inner.lock().unwrap().queue.len(),
            3,
            "live mode after clearing in_replay must emit DamageSpeech, IncidentSpeech, and ImpactReaction"
        );

        // A3-O4-5: Stage events (`FalseStart`, `SplitCrossed`, `StageFinished`, empty impact) emit ZERO chimes/cheers.
        eng.reset_stage_audio();
        eng.handle_stage_events(&[
            StageEvent::FalseStart { penalty_s: 10.0 },
            StageEvent::SplitCrossed { split_index: 1, time_s: 32.0 },
            StageEvent::StageFinished { total_time_s: 120.0 },
        ]);
        eng.trigger_impact(1.0, ImpactAudioKind::HardWall, 0.0);
        let silent_buf = eng.mix_offline(4800);
        assert!(
            silent_buf.iter().all(|&s| s.abs() < 1e-6),
            "A3-O4-5: non-retail chimes and empty-impact fallback must stay silent"
        );

        // A3-O4-8: WiperEngine uses exact `1.0 * amp.wiper_engine` (not `0.85 *`).
        let mut eng_w = AudioEngine::new(Path::new("/nonexistent_rbr"), "synthetic", true);
        eng_w.sfx.wiper_eng = Some(Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![1.0; 256],
        }));
        eng_w.sfx.wiper_up = None;
        eng_w.audio_ini.amp.wiper_engine = 0.8;
        eng_w.trigger_wiper_stroke_for_view(true, true);
        let q = eng_w.mailbox.inner.lock().unwrap();
        let wiper_gain = q.queue.iter().find_map(|(_, cmd)| match cmd {
            AudioCommand::PlayOneShot { gain, .. } => Some(*gain),
            _ => None,
        });
        assert!((wiper_gain.unwrap_or(0.0) - 0.8).abs() < 1e-5, "A3-O4-8: wiper_engine gain must be 1.0 * amp");

        // Sibling (`A6-O4-11`): `AudioMixerGains::from_ini_section` ignores NaN/Inf without zeroing valid base.
        let nan_doc = rbr_formats::ini::IniDoc::parse_str("[AUDIO]\nengine_vol = NaN\ntyres_vol = inf\ncodriver_vol = inf\n");
        let base = AudioMixerGains::default();
        let parsed = AudioMixerGains::from_ini_section(nan_doc.section("AUDIO").unwrap(), base);
        assert!((parsed.engine - base.engine).abs() < 1e-6);
        assert!((parsed.tyres - base.tyres).abs() < 1e-6);
        assert!((parsed.codriver - base.codriver).abs() < 1e-6);

        // T4C-L2-10: both stage audio resets must zero `shared_params.dc_ambient_slot`.
        eng.shared_params.dc_ambient_slot.store(2, Ordering::Relaxed);
        eng.dc_ambient_slot = 2;
        eng.reset_stage_audio_with_gear(1);
        assert_eq!(eng.shared_params.dc_ambient_slot.load(Ordering::Relaxed), 0);
        eng.shared_params.dc_ambient_slot.store(3, Ordering::Relaxed);
        eng.dc_ambient_slot = 3;
        eng.reset_stage_audio_for_state(&st);
        assert_eq!(eng.shared_params.dc_ambient_slot.load(Ordering::Relaxed), 0);

        // REG-A3a-3 (`A3a-O1-1`): `AudioEngine::update_replay` uses `speed_mps.abs()` for
        // `wheel_speeds_kmh` so reversing (`-10.0 m/s`) does not create false locked-wheel slip.
        eng.update_replay(2000.0, 0.2, -10.0, false, false);
        let (snap, _) = eng.shared_params.load_with_gen();
        assert!(
            (snap.speed_mps - 10.0).abs() < 1e-4,
            "REG-A3a-3: update_replay(-10 m/s) must publish speed_mps=10.0, got {}",
            snap.speed_mps
        );
        assert!(
            snap.wheel_speeds_kmh.iter().all(|&w| (w - 36.0).abs() < 1e-3),
            "REG-A3a-3: update_replay(-10 m/s) must publish wheel_speeds_kmh=[36.0; 4], got {:?}",
            snap.wheel_speeds_kmh
        );
        assert!(
            snap.wheel_slips.iter().all(|&s| s.abs() < 1e-3),
            "REG-A3a-3: update_replay(-10 m/s) must publish zero wheel_slips, got {:?}",
            snap.wheel_slips
        );

        // REG-A3a-2 (`A3a-O1-5`): `gravel_pings` loads loose-first up to 21 clips (falling back to
        // all 21 in `audio.dat`), and `countdown` falls back to `audio.dat` (`game/{go,one,two,three}.wav`)
        // when loose `Audio/Game/*.wav` files are absent.
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let dat_path = root.join("audio.dat");
        if dat_path.is_file() {
            let dat_bytes = std::fs::read(&dat_path).expect("read audio.dat");
            let archive = DatArchive::parse(&dat_bytes).expect("parse audio.dat");
            let tmp_empty = std::env::temp_dir().join(format!(
                "rbr_reg_a3a_2_empty_{}",
                std::process::id()
            ));
            let _ = std::fs::remove_dir_all(&tmp_empty);
            std::fs::create_dir_all(&tmp_empty).unwrap();

            let (amb_dat, _, _, _) =
                load_ambient_clips(&tmp_empty, Some((&dat_bytes, &archive)), None);
            assert_eq!(
                amb_dat.gravel_pings.len(),
                21,
                "REG-A3a-2: audio.dat fallback must load all 21 gravel_pings (not capped at 8)"
            );
            let sfx_dat = load_sound_effect_bank(&tmp_empty, Some((&dat_bytes, &archive)), 48_000, "E");
            assert!(
                sfx_dat.countdown.iter().all(Option::is_some),
                "REG-A3a-2: countdown must load Go/One/Two/Three.wav from audio.dat when loose files are absent"
            );

            // Loose `Audio/Impact/Grus/*.wav` (12 clips > old cap 8) must take precedence over `audio.dat`.
            let grus_dir = tmp_empty.join("Audio/Impact/Grus");
            std::fs::create_dir_all(&grus_dir).unwrap();
            let sample_wav = archive
                .find_by_path_suffix("impact/grus/01.wav")
                .or_else(|| archive.find_by_path_suffix("game/go.wav"))
                .and_then(|e| archive.entry_bytes(&dat_bytes, e))
                .expect("sample wav in audio.dat");
            for idx in 1..=12u32 {
                std::fs::write(grus_dir.join(format!("{idx:02}.wav")), sample_wav).unwrap();
            }
            let (amb_loose, _, _, _) =
                load_ambient_clips(&tmp_empty, Some((&dat_bytes, &archive)), None);
            assert_eq!(
                amb_loose.gravel_pings.len(),
                12,
                "REG-A3a-2: loose Audio/Impact/Grus (12 clips) must override audio.dat (21) and exceed cap 8"
            );
            let _ = std::fs::remove_dir_all(&tmp_empty);
        }
    }

    #[test]
    fn full_game_outer_r2_a3a_1_4_5_osnd_incar_replay_gravel_and_bov_bank() {
        // A3a-O2-1: `AudioEngine::effective_interior_view` honors `force_in_car_sound` in live
        // driving and ignores it in Replay (`last_in_replay == true` or `music_mode == Replay`).
        let mut engine = AudioEngine::new(Path::new(""), "test", true);
        let gains = AudioMixerGains {
            force_in_car_sound: true,
            ..AudioMixerGains::default()
        };
        engine.set_mixer_gains(gains);
        engine.last_in_replay = false;
        engine.music_mode = MusicMode::Off;
        assert!(
            engine.effective_interior_view(false),
            "A3a-O2-1: OSND_INCAR must force effective_interior_view(false) -> true during live driving"
        );
        engine.last_in_replay = true;
        assert!(
            !engine.effective_interior_view(false),
            "A3a-O2-1: OSND_INCAR must NOT force effective_interior_view during Replay"
        );

        // A3a-O2-4: `update_replay_frame` computes nonzero `gravel_debris_rate` on gravel surface
        // instead of hardcoding 0.0 (`CTireSnd::Update` `0x4d8290` stays active in Replay).
        let rf = ReplayAudioFrame {
            engine_rpm: 3500.0,
            throttle: 0.6,
            brake: 0.0,
            speed_mps: 22.0,
            gear_idx: 3,
            interior_view: false,
            wheel_grounded: [true; 4],
            wheel_speeds_kmh: [85.0; 4],
            wheel_surfaces: [SurfaceAudioClass::Gravel; 4],
            camera_distance_m: 10.0,
            ..ReplayAudioFrame::default()
        };
        engine.update_replay_frame(&rf);
        let (snap, _) = engine.shared_params.load_with_gen();
        assert!(
            snap.gravel_debris_rate > 0.1,
            "A3a-O2-4: gravel replay at 22 m/s must publish nonzero gravel_debris_rate, got {}",
            snap.gravel_debris_rate
        );

        // A3a-O2-5: `load_sound_effect_bank` loads `[CAR::OTHER].Valve` (`BlowOffValve.wav`)
        // exclusively and never appends unused `BlowOffValve2.wav`.
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
        let dat_path = root.join("audio.dat");
        if dat_path.is_file() {
            let dat_bytes = std::fs::read(&dat_path).expect("read audio.dat");
            let archive = DatArchive::parse(&dat_bytes).expect("parse audio.dat");
            let sfx = load_sound_effect_bank(&root, Some((&dat_bytes, &archive)), 48_000, "E");
            assert_eq!(
                sfx.bov.len(),
                1,
                "A3a-O2-5: legacy bov bank must contain only [CAR::OTHER].Valve (1 clip, excluding unused BlowOffValve2.wav), got {}",
                sfx.bov.len()
            );
        }
    }

    #[test]
    fn full_game_outer_r3_a3a_1_2_6_siren_replay_pause_and_birdstrike() {
        let mut engine = AudioEngine::new(Path::new(""), "test", true);

        // A3a-O3-2: `update_replay_frame` MUST propagate `frame.paused` into `self.vehicle_paused`.
        let mut rf = ReplayAudioFrame {
            engine_rpm: 3000.0,
            paused: true,
            ..ReplayAudioFrame::default()
        };
        engine.update_replay_frame(&rf);
        assert!(
            engine.vehicle_paused,
            "A3a-O3-2: update_replay_frame(paused=true) must sync self.vehicle_paused"
        );
        rf.paused = false;
        engine.update_replay_frame(&rf);
        assert!(
            !engine.vehicle_paused,
            "A3a-O3-2: update_replay_frame(paused=false) must clear self.vehicle_paused"
        );

        // A3a-O3-1: `trigger_spectator_siren` must push a 2D one-shot (`exterior_origin == false`)
        // so interior cameras do not attenuate it through the 1000 Hz cabin low-pass.
        let dc = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.5; 256],
        });
        engine.sfx.siren = Some(Arc::clone(&dc));
        engine.sfx.impacts_birdstrike = vec![Arc::clone(&dc)];
        engine.trigger_spectator_siren();
        {
            let mut inner = engine.mailbox.inner.lock().expect("lock mailbox");
            let (_, cmd) = inner.queue.pop_back().expect("siren enqueued");
            let AudioCommand::PlayOneShot {
                exterior_origin, ..
            } = cmd
            else {
                panic!("expected PlayOneShot for siren");
            };
            assert!(
                !exterior_origin,
                "A3a-O3-1: spectator siren must have exterior_origin=false (2D unattenuated)"
            );
        }

        // A3a-O3-6: `trigger_birdstrike` must tag `DistanceBus::Birdstrike` (`3..5 m` rolloff).
        assert!(engine.trigger_birdstrike(2));
        {
            let mut inner = engine.mailbox.inner.lock().expect("lock mailbox");
            let (_, cmd) = inner.queue.pop_back().expect("birdstrike enqueued");
            let AudioCommand::PlayOneShot { distance_bus, .. } = cmd else {
                panic!("expected PlayOneShot for birdstrike");
            };
            assert_eq!(
                distance_bus,
                crate::mixer::DistanceBus::Birdstrike,
                "A3a-O3-6: birdstrike must route through DistanceBus::Birdstrike"
            );
        }

        // R2-A3a-1: Concurrent writer/reader stress test verifying zero cross-field tears across
        // `AtomicVehicleParams` seqlock (`store_with_gen` vs `try_load_with_gen`).
        {
            let snap_a = AudioVehicleParams {
                gear_idx: 2,
                in_replay: false,
                interior_view: true,
                has_turbo_telemetry: true,
                turbo_load: 2.25,
                trans_torque_nm: 420.0,
                wheel_surface_ids: [17, 17, 17, 17],
                is_rally_school: true,
                ..AudioVehicleParams::default()
            };
            let snap_b = AudioVehicleParams {
                gear_idx: 5,
                in_replay: true,
                interior_view: false,
                has_turbo_telemetry: false,
                turbo_load: 0.25,
                trans_torque_nm: 55.0,
                wheel_surface_ids: [97, 97, 97, 97],
                is_rally_school: false,
                ..AudioVehicleParams::default()
            };
            let shared = Arc::new(AtomicVehicleParams::new(snap_a));
            let done = Arc::new(AtomicBool::new(false));
            let start = Arc::new(std::sync::Barrier::new(2));
            let w_shared = Arc::clone(&shared);
            let w_done = Arc::clone(&done);
            let w_start = Arc::clone(&start);
            let writer = std::thread::spawn(move || {
                w_start.wait();
                for i in 0..25_000u64 {
                    if (i & 1) == 0 {
                        w_shared.store_with_gen(snap_b, 1);
                    } else {
                        w_shared.store_with_gen(snap_a, 2);
                    }
                }
                w_done.store(true, Ordering::Release);
            });
            start.wait();
            let mut consistent_reads = 0usize;
            while !done.load(Ordering::Acquire) || consistent_reads < 64 {
                if let Some((p, _)) = shared.try_load_with_gen() {
                    let is_a = p.gear_idx == 2
                        && !p.in_replay
                        && p.interior_view
                        && p.has_turbo_telemetry
                        && (p.turbo_load - 2.25).abs() < 1e-5
                        && (p.trans_torque_nm - 420.0).abs() < 1e-4
                        && p.wheel_surface_ids == [17; 4]
                        && p.is_rally_school;
                    let is_b = p.gear_idx == 5
                        && p.in_replay
                        && !p.interior_view
                        && !p.has_turbo_telemetry
                        && (p.turbo_load - 0.25).abs() < 1e-5
                        && (p.trans_torque_nm - 55.0).abs() < 1e-4
                        && p.wheel_surface_ids == [97; 4]
                        && !p.is_rally_school;
                    assert!(
                        is_a || is_b,
                        "R2-A3a-1: observed cross-field torn read in AtomicVehicleParams: gear={} replay={} int={} turbo_tel={} turbo_load={} trans={} sids={:?} school={}",
                        p.gear_idx,
                        p.in_replay,
                        p.interior_view,
                        p.has_turbo_telemetry,
                        p.turbo_load,
                        p.trans_torque_nm,
                        p.wheel_surface_ids,
                        p.is_rally_school
                    );
                    consistent_reads += 1;
                }
            }
            writer.join().expect("seqlock writer thread");
            assert!(consistent_reads >= 64);
        }

        // R3-A3a-1: `set_engine_idle_rpm` and `set_engine_cam_scale` must publish through
        // `params_seq` seqlock (each advancing `params_seq` by `+2`), never raw `Relaxed` bypass.
        {
            let mut ae = AudioEngine::new(Path::new("/nonexistent"), "", true);
            let s0 = ae.shared_params.params_seq.load(Ordering::Acquire);
            ae.set_engine_idle_rpm(1200.0);
            let s1 = ae.shared_params.params_seq.load(Ordering::Acquire);
            assert_eq!(s1, s0 + 2, "R3-A3a-1: set_engine_idle_rpm must advance params_seq by 2");
            assert!((ae.shared_params.load_with_gen().0.engine_min_rpm - 900.0).abs() < 1e-3);
            ae.set_engine_cam_scale(0.65);
            let s2 = ae.shared_params.params_seq.load(Ordering::Acquire);
            assert_eq!(s2, s1 + 2, "R3-A3a-1: set_engine_cam_scale must advance params_seq by 2");
            assert!((ae.shared_params.load_with_gen().0.engine_cam_scale - 0.65).abs() < 1e-5);
        }

        // R3-A3a-2: Concurrent `&self` callers to `set_mixer_gains` and `set_car_audio_extras`
        // must serialize safely on the producer side without corrupting `seq` (odd-stranding or
        // lost updates) or producing cross-field torn reads on the wait-free RT reader side.
        {
            let eng = Arc::new(AudioEngine::new(Path::new("/nonexistent"), "", true));
            let gains_a = AudioMixerGains {
                engine: 0.25,
                codriver: 0.25,
                effects: 0.25,
                music: 0.25,
                tyres: 0.25,
                replay_music: 0.25,
                force_in_car_sound: false,
            };
            let gains_b = AudioMixerGains {
                engine: 0.85,
                codriver: 0.85,
                effects: 0.85,
                music: 0.85,
                tyres: 0.85,
                replay_music: 0.85,
                force_in_car_sound: true,
            };
            let extras_a = CarAudioExtras {
                radiator_leak_01: 0.2,
                wheel_broken_omega: [10.0; 4],
                dogring_rattle_freq_hz: 110.0,
                dogring_rattle_vol: 0.2,
            };
            let extras_b = CarAudioExtras {
                radiator_leak_01: 0.9,
                wheel_broken_omega: [75.0; 4],
                dogring_rattle_freq_hz: 320.0,
                dogring_rattle_vol: 0.9,
            };
            eng.set_mixer_gains(gains_a);
            eng.set_car_audio_extras(extras_a);
            let mg_seq0 = eng.shared_params.mixer_gains_seq.load(Ordering::Acquire);
            let ex_seq0 = eng.shared_params.car_extras_seq.load(Ordering::Acquire);
            let iters = 10_000u64;
            let bar = Arc::new(std::sync::Barrier::new(3));
            let done = Arc::new(AtomicBool::new(false));
            let w1 = {
                let eng = Arc::clone(&eng);
                let bar = Arc::clone(&bar);
                std::thread::spawn(move || {
                    bar.wait();
                    for _ in 0..iters {
                        eng.set_mixer_gains(gains_a);
                        eng.set_car_audio_extras(extras_a);
                    }
                })
            };
            let w2 = {
                let eng = Arc::clone(&eng);
                let bar = Arc::clone(&bar);
                std::thread::spawn(move || {
                    bar.wait();
                    for _ in 0..iters {
                        eng.set_mixer_gains(gains_b);
                        eng.set_car_audio_extras(extras_b);
                    }
                })
            };
            bar.wait();
            let mut checked = 0usize;
            while !done.load(Ordering::Acquire) {
                if let Some(g) = eng.shared_params.try_load_mixer_gains() {
                    let is_a = (g.engine - 0.25).abs() < 1e-5
                        && (g.replay_music - 0.25).abs() < 1e-5
                        && !g.force_in_car_sound;
                    let is_b = (g.engine - 0.85).abs() < 1e-5
                        && (g.replay_music - 0.85).abs() < 1e-5
                        && g.force_in_car_sound;
                    assert!(is_a || is_b, "R3-A3a-2: torn mixer_gains read: {g:?}");
                    checked += 1;
                }
                if let Some(e) = eng.shared_params.try_load_car_extras() {
                    let is_a = (e.radiator_leak_01 - 0.2).abs() < 1e-5
                        && (e.dogring_rattle_vol - 0.2).abs() < 1e-5
                        && (e.wheel_broken_omega[3] - 10.0).abs() < 1e-4;
                    let is_b = (e.radiator_leak_01 - 0.9).abs() < 1e-5
                        && (e.dogring_rattle_vol - 0.9).abs() < 1e-5
                        && (e.wheel_broken_omega[3] - 75.0).abs() < 1e-4;
                    assert!(is_a || is_b, "R3-A3a-2: torn car_extras read: {e:?}");
                    checked += 1;
                }
                if checked >= 200 && w1.is_finished() && w2.is_finished() {
                    done.store(true, Ordering::Release);
                }
            }
            w1.join().expect("mpsc writer 1");
            w2.join().expect("mpsc writer 2");
            let mg_seq1 = eng.shared_params.mixer_gains_seq.load(Ordering::Acquire);
            let ex_seq1 = eng.shared_params.car_extras_seq.load(Ordering::Acquire);
            assert_eq!(
                mg_seq1,
                mg_seq0 + 4 * iters,
                "R3-A3a-2: concurrent set_mixer_gains lost/corrupted seq ({mg_seq0} -> {mg_seq1})"
            );
            assert_eq!(
                ex_seq1,
                ex_seq0 + 4 * iters,
                "R3-A3a-2: concurrent set_car_audio_extras lost/corrupted seq ({ex_seq0} -> {ex_seq1})"
            );
            // Must never hang on even seq.
            let _ = eng.mixer_gains();
        }
    }

    #[test]
    fn outer_r5_r1_a3a_2_4_live_and_replay_trans_pinions_and_wheel_kinematics() {
        // `R1-A3a-2` & `R1-A3a-4`: Verify `update_vehicle_spatial` & `update_replay_frame`
        // plumb `trans_omega_out_rad_s` (raw wheel avg omega, NO `* 4.1`), `trans_teeth_{1,2}`
        // (including Neutral `0` and custom final-drive pinion), `has_wheel_hub_speeds`,
        // `wheel_hub_speeds_mps`, `wheel_slip_vels_mps` (rad/s), AND preserve exact `0.0`
        // `audio_slip_vel_rads` on pure lateral slide (`hub_speed_mps = 20, omega = 0`)!
        let mut eng = AudioEngine::new(&PathBuf::from("nonexistent"), "synthetic", true);
        let mut vs = rbr_physics::VehicleState {
            gear_idx: 2,
            trans_gear_pinion_teeth: 12,
            trans_final_drive_pinion_teeth: 63,
            engine_rpm: 3600.0,
            ..rbr_physics::VehicleState::default()
        };
        vs.linear_vel_phys = glam::Vec3::new(20.0, 0.0, 0.0); // pure lateral slide at 20 m/s
        for w in &mut vs.wheels {
            w.grounded = true;
            w.effective_radius_m = 0.315;
            w.angular_velocity = 0.0;
            w.hub_speed_mps = 20.0;
            w.audio_slip_vel_rads = 0.0; // exact retail `|v_long/R - omega| = 0`
        }
        // Wheel 0 spinning at 40 rad/s while grounded -> avg_wheel_omega = 10 rad/s:
        vs.wheels[0].angular_velocity = 40.0;
        vs.wheels[0].audio_slip_vel_rads = 40.0;
        eng.update_vehicle_spatial(
            &vs,
            &rbr_physics::CarInputs::default(),
            [rbr_physics::SurfaceType::Gravel; 4],
            true,
            0.0,
            0.0,
            0.0,
            [0.0; 4],
        );
        let (p_live, _) = eng.shared_params.load_with_gen();
        assert!(p_live.has_wheel_hub_speeds, "R1-A3a-4: live update must set has_wheel_hub_speeds");
        assert!(
            (p_live.wheel_hub_speeds_mps[1] - 20.0).abs() < 1e-3,
            "R1-A3a-4: live hub_speed_mps must propagate (got {})",
            p_live.wheel_hub_speeds_mps[1]
        );
        assert!(
            p_live.wheel_slip_vels_mps[1].abs() < 1e-4,
            "R1-A3a-2: pure lateral slide with audio_slip_vel_rads == 0.0 must stay 0.0 (not |v_hub|/R = 63.5), got {}",
            p_live.wheel_slip_vels_mps[1]
        );
        assert!(
            (p_live.wheel_slip_vels_mps[0] - 40.0).abs() < 1e-3,
            "R1-A3a-4: live audio_slip_vel_rads must pass in rad/s (got {})",
            p_live.wheel_slip_vels_mps[0]
        );
        assert_eq!(p_live.trans_teeth_1, 12, "R1-A3a-4: live trans_teeth_1 must propagate");
        assert_eq!(p_live.trans_teeth_2, 63, "R1-A3a-4: live trans_teeth_2 must propagate");
        assert!(
            (p_live.trans_omega_out_rad_s - 10.0).abs() < 1e-3,
            "R1-A3a-4: live trans_omega_out_rad_s must be raw avg_wheel_omega=10.0 (NOT *4.1), got {}",
            p_live.trans_omega_out_rad_s
        );

        // Replay path (`update_replay_frame`): Neutral `gear_idx = 1 -> trans_teeth_1 = 0`,
        // `trans_teeth_2 = 9`, `trans_omega_out_rad_s = wheel_omega` (no `* 4.1`), and
        // `wheel_slip_vels_mps` in `rad/s` (`|v_mps / 0.315 - omega|` for locked wheel at 15.75 m/s = 50 rad/s)!
        eng.update_replay_frame(&ReplayAudioFrame {
            engine_rpm: 2400.0,
            throttle: 0.0,
            brake: 0.0,
            speed_mps: 15.75, // 15.75 / 0.315 = 50.0 rad/s
            gear_idx: 1,      // Neutral -> Pinion = 0
            wheel_speeds_kmh: [0.0; 4], // locked wheels -> omega = 0
            wheel_grounded: [true; 4],
            wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
            interior_view: true,
            paused: false,
            camera_distance_m: 0.0,
            camera_cone_deg: 0.0,
            doppler_ratio: 1.0,
            source_pan: 0.0,
            wheel_pans: [0.0; 4],
            source_azimuth_deg: f32::NAN,
            wheel_azimuths_deg: [f32::NAN; 4],
            has_turbo: false,
            all_wheels_offroad: false,
            door_open_l: false,
            door_open_r: false,
            wheel_surface_ids: [0; 4],
            wheel_bump_vel_mps: [0.0; 4],
        });
        let (p_rep, _) = eng.shared_params.load_with_gen();
        assert_eq!(p_rep.trans_teeth_1, 0, "R1-A3a-4: Replay Neutral must set trans_teeth_1 = 0");
        assert_eq!(p_rep.trans_teeth_2, 9, "R1-A3a-4: Replay must use retail FinalDrive pinion 9");
        assert!(
            p_rep.has_wheel_hub_speeds && (p_rep.wheel_hub_speeds_mps[0] - 15.75).abs() < 1e-2,
            "R1-A3a-4: Replay must populate wheel_hub_speeds_mps = 15.75 (got {})",
            p_rep.wheel_hub_speeds_mps[0]
        );
        assert!(
            (p_rep.wheel_slip_vels_mps[0] - 50.0).abs() < 0.2,
            "R1-A3a-4: Replay locked wheel at 15.75 m/s must report ~50 rad/s (not 15.75 m/s), got {}",
            p_rep.wheel_slip_vels_mps[0]
        );
        // `R2-A3a-2`: Verify Replay `trans_omega_out_rad_s` directly on rolling wheels (`36 km/h = 10 m/s -> 31.746 rad/s`, NOT `* 4.1 = 130.16`)!
        eng.update_replay_frame(&ReplayAudioFrame {
            engine_rpm: 3000.0,
            throttle: 0.5,
            brake: 0.0,
            speed_mps: 10.0,
            gear_idx: 2,
            wheel_speeds_kmh: [36.0; 4], // 10.0 m/s / 0.315 m = 31.746 rad/s
            wheel_grounded: [true; 4],
            wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
            interior_view: true,
            paused: false,
            camera_distance_m: 0.0,
            camera_cone_deg: 0.0,
            doppler_ratio: 1.0,
            source_pan: 0.0,
            wheel_pans: [0.0; 4],
            source_azimuth_deg: f32::NAN,
            wheel_azimuths_deg: [f32::NAN; 4],
            has_turbo: false,
            all_wheels_offroad: false,
            door_open_l: false,
            door_open_r: false,
            wheel_surface_ids: [0; 4],
            wheel_bump_vel_mps: [0.0; 4],
        });
        let (p_rep_roll, _) = eng.shared_params.load_with_gen();
        assert!(
            (p_rep_roll.trans_omega_out_rad_s - (10.0 / 0.315)).abs() < 0.25,
            "R2-A3a-2: Replay trans_omega_out_rad_s must be raw wheel_omega (~31.75 rad/s, NOT * 4.1), got {}",
            p_rep_roll.trans_omega_out_rad_s
        );
    }
}
