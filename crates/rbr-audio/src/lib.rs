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

pub mod decoder;
pub mod dsp;
pub mod engine_synth;
pub mod fmod_synth;
pub mod mixer;

use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU8, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{SampleFormat, Stream};
use rbr_formats::dat::DatArchive;
use rbr_formats::ini::SoundMusicConfig;
use rbr_gameplay::StageEvent;
use rbr_physics::{CarInputs, SurfaceType, VehicleState};
use thiserror::Error;

pub use decoder::{
    AudioClip, MAX_COMPRESSED_AUDIO_BYTES, MAX_DECODED_FRAMES, StereoAudioClip, decode_audio_bytes,
    decode_audio_bytes_stereo, decode_ogg, decode_ogg_stereo, decode_wav, decode_wav_stereo,
    load_audio_file, load_audio_file_stereo,
};
pub use dsp::{Biquad, BusDspChain, ProceduralRainSynth};
pub use engine_synth::{EngineSynth, FmodBankSummary};
pub use fmod_synth::{
    DiscreteEventOutcome, FmodBankSynth, FmodContinuousEvent, FmodDiscreteEvent, FmodEvalParams,
    FmodOneShotBank, FmodPcmLoop, FmodTriggeredClip,
};
pub use mixer::{
    AmbientAudioClips, AudioVehicleParams, MAX_CODRIVER_QUEUE, MAX_ONE_SHOTS, MAX_RETIRED_CLIPS,
    MixerState, MusicMode, SurfaceAudioClass, UiSfxKind, VoiceBus,
};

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
            camera_cone_deg: 165.0,
            doppler_ratio: 1.0,
            source_pan: 0.0,
        }
    }
}

#[inline]
fn sanitize_f32(v: f32, default: f32) -> f32 {
    if v.is_finite() { v } else { default }
}

/// Lock-free atomic bridge transferring continuous telemetry to the `cpal` callback.
struct AtomicVehicleParams {
    engine_rpm: AtomicU32,
    throttle: AtomicU32,
    brake: AtomicU32,
    speed_mps: AtomicU32,
    boost_norm: AtomicU32,
    wheel_speed_kmh: AtomicU32,
    gear_idx: AtomicI32,
    camera_distance_m: AtomicU32,
    camera_cone_deg: AtomicU32,
    tyre_slip: AtomicU32,
    grounded_ratio: AtomicU32,
    scrape_intensity: AtomicU32,
    water_depth: AtomicU32,
    road_wetness: AtomicU32,
    rain_intensity: AtomicU32,
    wind_ambient: AtomicU32,
    crowd_level: AtomicU32,
    gravel_debris_rate: AtomicU32,
    wall_reflection_l: AtomicU32,
    wall_reflection_r: AtomicU32,
    doppler_ratio: AtomicU32,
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
    starter_active: AtomicBool,
    engine_running: AtomicBool,
}

impl AtomicVehicleParams {
    fn new(init: AudioVehicleParams) -> Self {
        Self {
            engine_rpm: AtomicU32::new(init.engine_rpm.to_bits()),
            throttle: AtomicU32::new(init.throttle.to_bits()),
            brake: AtomicU32::new(init.brake.to_bits()),
            speed_mps: AtomicU32::new(init.speed_mps.to_bits()),
            boost_norm: AtomicU32::new(init.boost_norm.to_bits()),
            wheel_speed_kmh: AtomicU32::new(init.wheel_speed_kmh.to_bits()),
            gear_idx: AtomicI32::new(init.gear_idx),
            camera_distance_m: AtomicU32::new(init.camera_distance_m.to_bits()),
            camera_cone_deg: AtomicU32::new(init.camera_cone_deg.to_bits()),
            tyre_slip: AtomicU32::new(init.tyre_slip.to_bits()),
            grounded_ratio: AtomicU32::new(init.grounded_ratio.to_bits()),
            scrape_intensity: AtomicU32::new(init.scrape_intensity.to_bits()),
            water_depth: AtomicU32::new(init.water_depth.to_bits()),
            road_wetness: AtomicU32::new(init.road_wetness.to_bits()),
            rain_intensity: AtomicU32::new(init.rain_intensity.to_bits()),
            wind_ambient: AtomicU32::new(init.wind_ambient.to_bits()),
            crowd_level: AtomicU32::new(init.crowd_level.to_bits()),
            gravel_debris_rate: AtomicU32::new(init.gravel_debris_rate.to_bits()),
            wall_reflection_l: AtomicU32::new(init.wall_reflection_l.to_bits()),
            wall_reflection_r: AtomicU32::new(init.wall_reflection_r.to_bits()),
            doppler_ratio: AtomicU32::new(init.doppler_ratio.to_bits()),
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
            starter_active: AtomicBool::new(init.starter_active),
            engine_running: AtomicBool::new(init.engine_running),
        }
    }

    fn store(&self, p: AudioVehicleParams) {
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
        self.wheel_speed_kmh
            .store(sanitize_f32(p.wheel_speed_kmh, 0.0).to_bits(), Ordering::Relaxed);
        self.gear_idx.store(p.gear_idx, Ordering::Relaxed);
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
        self.doppler_ratio
            .store(sanitize_f32(p.doppler_ratio, 1.0).to_bits(), Ordering::Relaxed);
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
        for wi in 0..4 {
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
        }
        self.starter_active
            .store(p.starter_active, Ordering::Relaxed);
        self.engine_running
            .store(p.engine_running, Ordering::Relaxed);
    }

    fn set_master_volume(&self, vol: f32) {
        self.master_volume
            .store(sanitize_f32(vol, 0.0).to_bits(), Ordering::Relaxed);
    }

    fn set_music_mode(&self, mode: MusicMode) {
        self.music_mode.store(mode as u8, Ordering::Relaxed);
    }

    fn set_vehicle_paused(&self, paused: bool) {
        self.vehicle_paused.store(paused, Ordering::Relaxed);
    }

    fn load(&self) -> AudioVehicleParams {
        let surface_class = SurfaceAudioClass::from_u8(self.surface_class.load(Ordering::Relaxed));
        let music_mode = match self.music_mode.load(Ordering::Relaxed) {
            1 => MusicMode::Frontend,
            2 => MusicMode::ServicePark,
            3 => MusicMode::Replay,
            _ => MusicMode::Off,
        };
        AudioVehicleParams {
            engine_rpm: f32::from_bits(self.engine_rpm.load(Ordering::Relaxed)),
            throttle: f32::from_bits(self.throttle.load(Ordering::Relaxed)),
            brake: f32::from_bits(self.brake.load(Ordering::Relaxed)),
            speed_mps: f32::from_bits(self.speed_mps.load(Ordering::Relaxed)),
            boost_norm: f32::from_bits(self.boost_norm.load(Ordering::Relaxed)),
            wheel_speed_kmh: f32::from_bits(self.wheel_speed_kmh.load(Ordering::Relaxed)),
            gear_idx: self.gear_idx.load(Ordering::Relaxed),
            camera_distance_m: f32::from_bits(self.camera_distance_m.load(Ordering::Relaxed)),
            camera_cone_deg: f32::from_bits(self.camera_cone_deg.load(Ordering::Relaxed)),
            tyre_slip: f32::from_bits(self.tyre_slip.load(Ordering::Relaxed)),
            grounded_ratio: f32::from_bits(self.grounded_ratio.load(Ordering::Relaxed)),
            scrape_intensity: f32::from_bits(self.scrape_intensity.load(Ordering::Relaxed)),
            water_depth: f32::from_bits(self.water_depth.load(Ordering::Relaxed)),
            road_wetness: f32::from_bits(self.road_wetness.load(Ordering::Relaxed)),
            rain_intensity: f32::from_bits(self.rain_intensity.load(Ordering::Relaxed)),
            wind_ambient: f32::from_bits(self.wind_ambient.load(Ordering::Relaxed)),
            crowd_level: f32::from_bits(self.crowd_level.load(Ordering::Relaxed)),
            gravel_debris_rate: f32::from_bits(self.gravel_debris_rate.load(Ordering::Relaxed)),
            wall_reflection_l: f32::from_bits(self.wall_reflection_l.load(Ordering::Relaxed)),
            wall_reflection_r: f32::from_bits(self.wall_reflection_r.load(Ordering::Relaxed)),
            doppler_ratio: f32::from_bits(self.doppler_ratio.load(Ordering::Relaxed)),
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
            starter_active: self.starter_active.load(Ordering::Relaxed),
            engine_running: self.engine_running.load(Ordering::Relaxed),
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
    },
    EnqueueCodriverClip(Arc<AudioClip>),
}

struct MailboxInner {
    queue: VecDeque<AudioCommand>,
    retired: Vec<Arc<AudioClip>>,
}

/// Bounded RT mailbox with atomic out-of-band stage reset and off-thread clip retirement.
struct AudioMailbox {
    inner: Mutex<MailboxInner>,
    /// Incremented by `reset_stage_audio()` so reset ALWAYS takes effect even if `queue` is full.
    reset_generation: AtomicU64,
    applied_reset_generation: AtomicU64,
}

impl AudioMailbox {
    fn new() -> Self {
        let mb = Self {
            inner: Mutex::new(MailboxInner {
                queue: VecDeque::with_capacity(MAX_PENDING_COMMANDS),
                retired: Vec::with_capacity(MAX_MAILBOX_RETIRED),
            }),
            reset_generation: AtomicU64::new(0),
            applied_reset_generation: AtomicU64::new(0),
        };
        // Pre-initialize std::sync::Mutex lazy OnceBox off the RT thread (macOS allocates 64 B on first lock).
        drop(mb.inner.lock());
        mb
    }

    /// Producer-side enqueue: reclaims retired clips on the main thread and enforces strict
    /// `MAX_PENDING_COMMANDS` backlog cap (so a stalled/absent consumer never grows memory).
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
                    .position(|c| {
                        !matches!(
                            c,
                            AudioCommand::PlayOneShot {
                                bus: VoiceBus::Ui,
                                ..
                            }
                        )
                    })
                    .unwrap_or(0);
                if let Some(evicted) = inner.queue.remove(drop_idx) {
                    match evicted {
                        AudioCommand::PlayOneShot { clip, .. }
                        | AudioCommand::EnqueueCodriverClip(clip) => to_drop.push(clip),
                    }
                }
            }
            inner.queue.push_back(cmd);
        }
        drop(to_drop);
    }

    /// Producer-side stage reset: increments atomic generation (always succeeds!) and purges
    /// pending Stage/CoDriver commands off the RT thread.
    fn request_stage_reset(&self) {
        self.reset_generation.fetch_add(1, Ordering::Release);
        let mut to_drop: Vec<Arc<AudioClip>> = Vec::new();
        if let Ok(mut inner) = self.inner.lock() {
            if !inner.retired.is_empty() {
                to_drop.append(&mut inner.retired);
            }
            let mut kept = VecDeque::with_capacity(MAX_PENDING_COMMANDS);
            while let Some(cmd) = inner.queue.pop_front() {
                match cmd {
                    AudioCommand::PlayOneShot {
                        bus: VoiceBus::Ui, ..
                    } => kept.push_back(cmd),
                    AudioCommand::PlayOneShot { clip, .. }
                    | AudioCommand::EnqueueCodriverClip(clip) => to_drop.push(clip),
                }
            }
            inner.queue = kept;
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
}

/// RT-safe synchronization step called inside the audio callback (zero allocations/frees, bounded work).
fn sync_mixer_inputs(
    mixer: &mut MixerState,
    shared_params: &AtomicVehicleParams,
    mailbox: &AudioMailbox,
) {
    mixer.set_params(shared_params.load());

    // 1. Atomic out-of-band stage reset (lock-free, works even when queue is contended or full).
    let target_gen = mailbox.reset_generation.load(Ordering::Acquire);
    let applied_gen = mailbox.applied_reset_generation.load(Ordering::Relaxed);
    if target_gen != applied_gen {
        mixer.reset_stage_state();
        mailbox
            .applied_reset_generation
            .store(target_gen, Ordering::Release);
    }

    // 2. Bounded command drain + zero-alloc transfer of retired clips back to main-thread sink.
    if let Ok(mut inner) = mailbox.inner.try_lock() {
        mixer.drain_retired_into(&mut inner.retired);
        let mut consumed = 0usize;
        while consumed < MAX_COMMANDS_PER_BLOCK {
            let Some(cmd) = inner.queue.pop_front() else {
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
                } => mixer.play_one_shot_on_bus(clip, gain, pitch, pan, bus),
                AudioCommand::EnqueueCodriverClip(clip) => mixer.enqueue_codriver_clip(clip),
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
    bov: Vec<Arc<AudioClip>>,
    bangs: Vec<Arc<AudioClip>>,
    impacts_hard: Vec<Arc<AudioClip>>,
    impacts_wood: Vec<Arc<AudioClip>>,
    impacts_panel: Vec<Arc<AudioClip>>,
    impacts_soft: Vec<Arc<AudioClip>>,
    wiper_up: Option<Arc<AudioClip>>,
    wiper_down: Option<Arc<AudioClip>>,
    wiper_eng: Option<Arc<AudioClip>>,
    water_splash: Option<Arc<AudioClip>>,
    crowd_cheer: Option<Arc<AudioClip>>,
    ui_cursor_up: Option<Arc<AudioClip>>,
    ui_cursor_down: Option<Arc<AudioClip>>,
    ui_confirm: Option<Arc<AudioClip>>,
    ui_back: Option<Arc<AudioClip>>,
    ui_error: Option<Arc<AudioClip>>,
    split_chime: Arc<AudioClip>,
    finish_chime: Arc<AudioClip>,
    warning_chime: Arc<AudioClip>,
}

/// Top-level native audio engine owned by `rbr-viewer` or headless test harnesses.
pub struct AudioEngine {
    pub sample_rate: u32,
    pub engine_bank_label: String,
    pub fmod_bank: Option<FmodBankSummary>,
    pub output_active: bool,
    pub replay_music_track: Option<String>,
    _stream: Option<Stream>,
    headless_mixer: Option<Arc<Mutex<MixerState>>>,
    shared_params: Arc<AtomicVehicleParams>,
    mailbox: Arc<AudioMailbox>,
    sfx: SoundEffectBank,
    fmod_oneshots: Option<FmodOneShotBank>,
    last_interior_view: bool,
    last_throttle: f32,
    prev_water_depth: f32,
    prev_broken_props: u32,
    rain_intensity: f32,
    wind_ambient: f32,
    crowd_level: f32,
    wall_reflection_l: f32,
    wall_reflection_r: f32,
    doppler_ratio: f32,
    music_mode: MusicMode,
    vehicle_paused: bool,
    codriver_cache: HashMap<PathBuf, Arc<AudioClip>>,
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
        let (engine, fmod_oneshots) =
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
        let dat_bytes = std::fs::read(game_root.join("audio.dat")).ok();
        let dat_archive = dat_bytes.as_deref().and_then(|b| DatArchive::parse(b).ok());
        let dat_ctx = dat_bytes
            .as_deref()
            .zip(dat_archive.as_ref());

        let (ambient_clips, replay_music_track) =
            load_ambient_clips(game_root, dat_ctx, music_seed);
        let mixer = MixerState::new(48_000.0, engine, normal_clips, skid_clips)
            .with_fmod_oneshots(fmod_oneshots.clone())
            .with_ambient_clips(ambient_clips);

        let shared_params = Arc::new(AtomicVehicleParams::new(AudioVehicleParams::default()));
        let mailbox = Arc::new(AudioMailbox::new());

        let (stream, headless_mixer, sample_rate, device_active) = if headless {
            let m = Arc::new(Mutex::new(mixer));
            // Pre-initialize lazy Mutex OnceBox off the RT thread.
            drop(m.lock());
            (None, Some(m), 48_000u32, false)
        } else {
            match open_cpal_stream(mixer, Arc::clone(&shared_params), Arc::clone(&mailbox)) {
                Ok((s, sr)) => (Some(s), None, sr, true),
                Err((err, fallback_mixer)) => {
                    eprintln!("rbr-audio: audio device unavailable ({err}), running silent/offline");
                    let sr = fallback_mixer.sample_rate.round() as u32;
                    (
                        None,
                        Some(Arc::new(Mutex::new(*fallback_mixer))),
                        sr.max(8_000),
                        false,
                    )
                }
            }
        };

        let sfx = load_sound_effect_bank(game_root, dat_ctx, sample_rate);

        Self {
            sample_rate,
            engine_bank_label,
            fmod_bank,
            output_active: device_active,
            replay_music_track,
            _stream: stream,
            headless_mixer,
            shared_params,
            mailbox,
            sfx,
            fmod_oneshots,
            last_interior_view: false,
            last_throttle: 0.0,
            prev_water_depth: 0.0,
            prev_broken_props: 0,
            rain_intensity: 0.0,
            wind_ambient: 0.15,
            crowd_level: 0.0,
            wall_reflection_l: 0.0,
            wall_reflection_r: 0.0,
            doppler_ratio: 1.0,
            music_mode: MusicMode::Off,
            vehicle_paused: false,
            codriver_cache: HashMap::new(),
            rng_counter: 0,
            muted: false,
        }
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
        self.doppler_ratio = sanitize_f32(doppler_ratio, 1.0).clamp(0.70, 1.40);
    }

    /// Selects active background music mode (`RBR!0x004b4760`: Frontend / Service Park / Replay / Off).
    pub fn set_music_mode(&mut self, mode: MusicMode) {
        self.music_mode = mode;
        self.shared_params.set_music_mode(mode);
    }

    /// Pauses or resumes continuous vehicle/stage audio while keeping UI SFX and menu music active.
    pub fn set_vehicle_paused(&mut self, paused: bool) {
        self.vehicle_paused = paused;
        self.shared_params.set_vehicle_paused(paused);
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

    /// Triggers a spatialized collision/prop impact sound (`pan` in `[-1.0, 1.0]`).
    pub fn trigger_impact(&mut self, intensity: f32, kind: ImpactAudioKind, pan: f32) {
        if self.muted {
            return;
        }
        let intensity = sanitize_f32(intensity, 0.0).clamp(0.0, 1.0);
        let pan = sanitize_f32(pan, 0.0).clamp(-1.0, 1.0);
        if intensity < 0.08 {
            return;
        }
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
            self.play_one_shot_panned(
                Arc::clone(&self.sfx.warning_chime),
                0.35 + intensity * 0.40,
                0.70,
                pan,
            );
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
        let gain = (0.28 + intensity * 0.62) * if self.last_interior_view { 0.90 } else { 1.0 };
        self.play_one_shot_panned(clip, gain, pitch, pan);
    }

    /// Triggers a water-crossing splash transient when entering a `.col` water ford.
    pub fn trigger_water_splash(&self, intensity: f32) {
        if self.muted {
            return;
        }
        let intensity = sanitize_f32(intensity, 0.0).clamp(0.0, 1.0);
        if let Some(clip) = &self.sfx.water_splash {
            self.play_one_shot(
                Arc::clone(clip),
                (0.32 + intensity * 0.50).clamp(0.0, 0.90),
                0.95,
            );
        }
    }

    /// Triggers a celebratory crowd cheer at stage start/finish.
    pub fn trigger_crowd_cheer(&self, intensity: f32) {
        if self.muted {
            return;
        }
        let intensity = sanitize_f32(intensity, 0.0).clamp(0.0, 1.0);
        if let Some(clip) = &self.sfx.crowd_cheer {
            self.play_one_shot(
                Arc::clone(clip),
                (0.24 + intensity * 0.36).clamp(0.0, 0.65),
                1.0,
            );
        }
    }

    /// Triggers authentic wiper motor + up/down swish (`RBR!0x004ad490`: `CAR::WIPER`) using the
    /// last known view. Prefer `trigger_wiper_stroke_for_view` when a camera switch may coincide.
    ///
    /// Provenance: rbr_sse_non4gb:0x004ad490
    pub fn trigger_wiper_stroke(&mut self, moving_up: bool) {
        self.trigger_wiper_stroke_for_view(moving_up, self.last_interior_view);
    }

    /// Triggers authentic wiper motor + up/down swish (`RBR!0x004ad490`) for the explicit current
    /// `interior_view` so coincident camera switches apply the exact current-view gain.
    ///
    /// Provenance: rbr_sse_non4gb:0x004ad490
    pub fn trigger_wiper_stroke_for_view(&mut self, moving_up: bool, interior_view: bool) {
        self.last_interior_view = interior_view;
        if self.muted {
            return;
        }
        let scale = if interior_view { 1.0 } else { 0.35 };
        if let Some(eng) = &self.sfx.wiper_eng {
            self.play_one_shot(Arc::clone(eng), 0.22 * scale, 1.0);
        }
        let swipe = if moving_up {
            self.sfx.wiper_up.as_ref()
        } else {
            self.sfx.wiper_down.as_ref()
        };
        if let Some(clip) = swipe {
            self.play_one_shot(Arc::clone(clip), 0.28 * scale, 1.0);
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
            if interior_view { 0.0 } else { 165.0 },
        );
    }

    /// Updates continuous telemetry parameters including exact 3D camera distance (meters) and
    /// cone angle relative to the car forward axis (`0..=180` deg) for FMOD Studio 3D mic curves.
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
        self.last_interior_view = interior_view;
        self.last_throttle = sanitize_f32(inputs.throttle, 0.0).clamp(0.0, 1.0);

        let speed_mps = sanitize_f32(vehicle.linear_vel_phys.length(), 0.0).clamp(0.0, 150.0);
        let mut grounded = 0usize;
        let mut slip_sum = 0.0f32;
        let mut wheel_speeds_kmh = [0.0f32; 4];
        let mut wheel_grounded = [false; 4];
        let mut wheel_slips = [0.0f32; 4];
        let mut wheel_surfaces = [SurfaceAudioClass::Gravel; 4];

        for (i, w) in vehicle.wheels.iter().enumerate() {
            let r_eff = sanitize_f32(w.effective_radius_m, 0.315).clamp(0.15, 0.65);
            let omega = sanitize_f32(w.angular_velocity, 0.0).abs();
            // Authentic per-wheel linear tread speed (`0.0` when locked!).
            wheel_speeds_kmh[i] = (omega * r_eff * 3.6).clamp(0.0, 350.0);
            wheel_grounded[i] = w.grounded;
            wheel_surfaces[i] = SurfaceAudioClass::from_surface_type(wheel_surface_types[i]);
            if w.grounded {
                grounded += 1;
                let s = (sanitize_f32(w.slip_ratio, 0.0).abs() * 1.4
                    + sanitize_f32(w.slip_angle, 0.0).abs() * 2.2)
                    .clamp(0.0, 1.5);
                slip_sum += s;
                wheel_slips[i] =
                    ((s - 0.14).clamp(0.0, 1.0) * (speed_mps / 4.5).clamp(0.0, 1.0)).clamp(0.0, 1.0);
            }
        }
        let grounded_ratio = grounded as f32 / 4.0;
        let avg_slip = if grounded > 0 {
            ((slip_sum / grounded as f32) - 0.14).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let tyre_slip = avg_slip * (speed_mps / 4.5).clamp(0.0, 1.0);
        let avg_wheel_kmh =
            0.25 * (wheel_speeds_kmh[0] + wheel_speeds_kmh[1] + wheel_speeds_kmh[2] + wheel_speeds_kmh[3]);
        let boost_norm = sanitize_f32(vehicle.turbo_spool, 0.0)
            .max((sanitize_f32(vehicle.boost_bar, 0.0) / 2.2).clamp(0.0, 1.0))
            .clamp(0.0, 1.0);

        let water_depth = (sanitize_f32(vehicle.water_depth_m, 0.0) / 0.45).clamp(0.0, 1.0);
        if !self.muted && water_depth > 0.12 && self.prev_water_depth <= 0.08 && speed_mps > 3.5 {
            self.trigger_water_splash((speed_mps / 18.0).clamp(0.3, 1.0));
        }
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

        self.shared_params.store(AudioVehicleParams {
            engine_rpm: sanitize_f32(vehicle.engine_rpm, 1100.0),
            throttle: self.last_throttle,
            brake: sanitize_f32(inputs.brake, 0.0).clamp(0.0, 1.0),
            speed_mps,
            boost_norm,
            wheel_speed_kmh: avg_wheel_kmh,
            gear_idx: vehicle.gear_idx as i32,
            camera_distance_m: sanitize_f32(camera_distance_m, 4.5).clamp(0.0, 1500.0),
            camera_cone_deg: sanitize_f32(camera_cone_deg, 0.0).clamp(0.0, 180.0),
            tyre_slip,
            grounded_ratio,
            scrape_intensity,
            water_depth,
            road_wetness: sanitize_f32(vehicle.road_wetness, 0.0).clamp(0.0, 1.0),
            rain_intensity: self.rain_intensity,
            wind_ambient: self.wind_ambient,
            crowd_level: self.crowd_level,
            gravel_debris_rate,
            wall_reflection_l: self.wall_reflection_l,
            wall_reflection_r: self.wall_reflection_r,
            doppler_ratio: self.doppler_ratio,
            surface_class: dominant_surf,
            interior_view,
            music_mode: self.music_mode,
            vehicle_paused: self.vehicle_paused,
            master_volume: if self.muted { 0.0 } else { 0.85 },
            has_per_wheel_state: true,
            wheel_speeds_kmh,
            wheel_grounded,
            wheel_surfaces,
            wheel_slips,
            starter_active: vehicle.starter_active,
            engine_running: !vehicle.stalled && !vehicle.hydrolocked,
            source_pan: sanitize_f32(source_pan, 0.0).clamp(-1.0, 1.0),
        });
    }

    /// Updates continuous engine and tyre roll audio from a full recorded replay telemetry frame
    /// (preserving gear, brake, per-wheel spin/surfaces, 3D camera distance/cone, Doppler, and pan).
    pub fn update_replay_frame(&mut self, frame: &ReplayAudioFrame) {
        self.last_interior_view = frame.interior_view;
        let rpm = sanitize_f32(frame.engine_rpm, 1100.0).clamp(0.0, 20_000.0);
        let throttle = sanitize_f32(frame.throttle, 0.0).clamp(0.0, 1.0);
        let brake = sanitize_f32(frame.brake, 0.0).clamp(0.0, 1.0);
        let speed_mps = sanitize_f32(frame.speed_mps, 0.0).clamp(0.0, 150.0);
        self.last_throttle = throttle;

        let wheel_speeds_kmh = frame
            .wheel_speeds_kmh
            .map(|w| sanitize_f32(w, 0.0).clamp(0.0, 350.0));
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

        self.shared_params.store(AudioVehicleParams {
            engine_rpm: rpm,
            throttle,
            brake,
            speed_mps,
            boost_norm: ((rpm - 3200.0) / 4200.0).clamp(0.0, 1.0) * throttle,
            wheel_speed_kmh: avg_wheel_kmh,
            gear_idx: frame.gear_idx,
            camera_distance_m: sanitize_f32(frame.camera_distance_m, 4.5).clamp(0.0, 1500.0),
            camera_cone_deg: sanitize_f32(frame.camera_cone_deg, 0.0).clamp(0.0, 180.0),
            tyre_slip: 0.0,
            grounded_ratio,
            scrape_intensity: 0.0,
            water_depth: 0.0,
            road_wetness: 0.0,
            rain_intensity: self.rain_intensity,
            wind_ambient: self.wind_ambient,
            crowd_level: self.crowd_level,
            gravel_debris_rate: 0.0,
            wall_reflection_l: self.wall_reflection_l,
            wall_reflection_r: self.wall_reflection_r,
            doppler_ratio: sanitize_f32(frame.doppler_ratio, 1.0).clamp(0.70, 1.40),
            surface_class: dominant_surf,
            interior_view: frame.interior_view,
            music_mode: self.music_mode,
            vehicle_paused: frame.paused,
            master_volume: if self.muted { 0.0 } else { 0.80 },
            has_per_wheel_state: true,
            wheel_speeds_kmh,
            wheel_grounded: frame.wheel_grounded,
            wheel_surfaces: frame.wheel_surfaces,
            wheel_slips: [0.0; 4],
            starter_active: false,
            engine_running: rpm > 200.0,
            source_pan: sanitize_f32(frame.source_pan, 0.0).clamp(-1.0, 1.0),
        });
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
        let kmh = sanitize_f32(speed_mps, 0.0).clamp(0.0, 150.0) * 3.6;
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
            camera_cone_deg: if interior_view { 0.0 } else { 165.0 },
            doppler_ratio: self.doppler_ratio,
            source_pan: 0.0,
        });
    }

    /// Dispatches discrete stage gameplay & mechanical events into authored FMOD discrete graphs,
    /// legacy one-shot SFX fallbacks (only when the bank event is missing), and co-driver voice clips.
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
                    if *digit == 0 {
                        self.trigger_crowd_cheer(0.65);
                    }
                }
                StageEvent::FalseStart { .. }
                | StageEvent::CallForHelpReset { .. }
                | StageEvent::SpareTyreChanged { .. } => {
                    self.play_one_shot(Arc::clone(&self.sfx.warning_chime), 0.75, 1.0);
                }
                StageEvent::SplitCrossed { .. } => {
                    self.play_one_shot(Arc::clone(&self.sfx.split_chime), 0.75, 1.0);
                }
                StageEvent::StageFinished { .. } => {
                    self.play_one_shot(Arc::clone(&self.sfx.finish_chime), 0.85, 1.0);
                    self.trigger_crowd_cheer(1.0);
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
                StageEvent::GearChanged { new_gear, .. } => {
                    if self
                        .fmod_oneshots
                        .as_ref()
                        .is_some_and(FmodOneShotBank::has_gear_event)
                    {
                        // Shared with `FmodBankSynth::step_shift_recurrence` (`0x14000aa00`):
                        // publishing `gear_idx` ensures rapid shifts follow the exact daemon
                        // debounce recurrence and trigger `gear_int`/`gear_ext` on the accepted block.
                        self.shared_params
                            .gear_idx
                            .store(*new_gear as i32, Ordering::Relaxed);
                    } else if !self.sfx.dogring.is_empty() {
                        let idx = self.next_idx(self.sfx.dogring.len());
                        let clip = Arc::clone(&self.sfx.dogring[idx]);
                        self.play_one_shot(clip, 0.45, 1.0);
                    }
                }
                StageEvent::TurboBlowOff { intensity } => {
                    let draw = self.next_draw_01();
                    let inten = sanitize_f32(*intensity, 0.0).clamp(0.0, 1.0);
                    let outcome = self.fmod_oneshots.as_ref().map_or(
                        DiscreteEventOutcome::EventMissing,
                        |o| o.eval_blowoff(self.last_interior_view, inten, draw),
                    );
                    match outcome {
                        DiscreteEventOutcome::Triggered(clips) => {
                            for c in clips {
                                self.play_one_shot(
                                    c.clip,
                                    c.gain * inten.clamp(0.3, 1.0),
                                    c.pitch,
                                );
                            }
                        }
                        DiscreteEventOutcome::EventExistsNoEligible => {}
                        DiscreteEventOutcome::EventMissing => {
                            if !self.sfx.bov.is_empty() {
                                let idx = self.next_idx(self.sfx.bov.len());
                                let clip = Arc::clone(&self.sfx.bov[idx]);
                                self.play_one_shot(clip, 0.42 * inten.clamp(0.3, 1.0), 1.0);
                            }
                        }
                    }
                }
                StageEvent::ExhaustBackfire { intensity } => {
                    let draw = self.next_draw_01();
                    let inten = sanitize_f32(*intensity, 0.0).clamp(0.0, 1.0);
                    let outcome = self.fmod_oneshots.as_ref().map_or(
                        DiscreteEventOutcome::EventMissing,
                        |o| {
                            o.eval_backfire(
                                self.last_interior_view,
                                inten,
                                self.last_throttle,
                                draw,
                            )
                        },
                    );
                    match outcome {
                        DiscreteEventOutcome::Triggered(clips) => {
                            for c in clips {
                                self.play_one_shot(c.clip, c.gain, c.pitch);
                            }
                        }
                        DiscreteEventOutcome::EventExistsNoEligible => {}
                        DiscreteEventOutcome::EventMissing => {
                            if !self.sfx.bangs.is_empty() {
                                let idx = self.next_idx(self.sfx.bangs.len());
                                let clip = Arc::clone(&self.sfx.bangs[idx]);
                                self.play_one_shot(clip, 0.55 * inten.clamp(0.3, 1.0), 1.0);
                            }
                        }
                    }
                }
                StageEvent::ChassisImpact { intensity } => {
                    self.trigger_impact(*intensity, ImpactAudioKind::HardWall, 0.0);
                }
            }
        }
    }

    /// Full ordered stage audio reset (on stage restart, replay seek, or wrap): retires active
    /// stage one-shots & co-driver speech, resets reflection delay lines, rain synth, FMOD shift
    /// fluctuation & DSP state, and telemetry baselines without disturbing UI clicks or menu music.
    pub fn reset_stage_audio(&mut self) {
        self.prev_water_depth = 0.0;
        self.prev_broken_props = 0;
        self.wall_reflection_l = 0.0;
        self.wall_reflection_r = 0.0;
        self.doppler_ratio = 1.0;
        self.mailbox.request_stage_reset();
    }

    /// Smoothly mutes or unmutes the real-time mixer output lock-free.
    pub fn set_muted(&mut self, muted: bool) {
        self.muted = muted;
        self.shared_params
            .set_master_volume(if muted { 0.0 } else { 0.85 });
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

    fn play_one_shot_panned(&self, clip: Arc<AudioClip>, gain: f32, pitch: f32, pan: f32) {
        self.play_one_shot_on_bus(clip, gain, pitch, pan, VoiceBus::Stage);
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

fn load_clip_opt(path: &Path) -> Option<Arc<AudioClip>> {
    load_audio_file(path).ok().map(Arc::new)
}

fn load_stereo_clip_opt(path: &Path) -> Option<Arc<StereoAudioClip>> {
    load_audio_file_stereo(path).ok().map(Arc::new)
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
    decode_audio_bytes_stereo(raw).ok().map(Arc::new)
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
    let Ok(rd) = std::fs::read_dir(dir) else {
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
/// from `Audio/` and `audio.dat`.
///
/// Provenance: rbr_sse_non4gb:0x004aae10, rbr_sse_non4gb:0x004b4760, rbr_sse_non4gb:0x004d69a0,
/// rbr_sse_non4gb:0x004d6cb0, rbr_sse_non4gb:0x004d7330
fn load_ambient_clips(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    music_seed: u32,
) -> (AmbientAudioClips, Option<String>) {
    let water_normal = load_clip_opt(&game_root.join("Audio/Surfaces/Normal/normwater.wav"))
        .or_else(|| load_dat_clip(dat, "surfaces/normal/water.wav"));
    let water_skid = load_clip_opt(&game_root.join("Audio/Surfaces/Skid/skidwater.wav"))
        .or_else(|| load_dat_clip(dat, "surfaces/skid/skidwater.wav"))
        .or_else(|| water_normal.clone());
    let wall_scrape = load_dat_clip(dat, "impact/addon/skrynkel.wav")
        .or_else(|| load_clip_opt(&game_root.join("Audio/Impact/Addon/skrynkel.wav")));
    let rumble = load_clip_opt(&game_root.join("Audio/Cars/Effects/Rumble.wav"))
        .or_else(|| load_dat_clip(dat, "cars/effects/rumble.wav"));
    let wind = load_dat_clip(dat, "ambient/wind.wav")
        .or_else(|| load_clip_opt(&game_root.join("Audio/Ambient/wind.wav")));
    let crowd = load_dat_clip(dat, "ambient/crowd.wav")
        .or_else(|| load_clip_opt(&game_root.join("Audio/Ambient/crowd.wav")));
    let music_cfg = SoundMusicConfig::load_from_game_root(game_root);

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
    // Authentic `RBR!0x004b4760` numbered `MUSICPC::REPLAY` selection avoiding frontend track when possible.
    let replay_track_path = music_cfg
        .select_replay_track(
            music_seed,
            music_seed,
            Some(music_cfg.frontend_track.as_str()),
        )
        .map(str::to_string);
    let music_replay_stereo = replay_track_path
        .as_deref()
        .and_then(|p| load_music_track_stereo(game_root, dat, p, "music/cy.ogg"))
        .or_else(|| music_frontend_stereo.clone());

    let mut gravel_pings = load_dat_dir_clips(dat, "impact/grus", ".wav", 8);
    if gravel_pings.is_empty() {
        gravel_pings = load_dir_wavs(&game_root.join("Audio/Impact/Grus"), 8);
    }

    (
        AmbientAudioClips {
            water_normal,
            water_skid,
            wall_scrape,
            wind,
            crowd,
            gravel_pings,
            rumble,
            music_frontend: None,
            music_service_park: None,
            music_replay: None,
            music_frontend_stereo,
            music_service_park_stereo,
            music_replay_stereo,
        },
        replay_track_path,
    )
}

fn load_sound_effect_bank(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    sample_rate: u32,
) -> SoundEffectBank {
    let countdown = [
        load_clip_opt(&game_root.join("Audio/Game/Go.wav")),
        load_clip_opt(&game_root.join("Audio/Game/One.wav")),
        load_clip_opt(&game_root.join("Audio/Game/Two.wav")),
        load_clip_opt(&game_root.join("Audio/Game/Three.wav")),
    ];
    let countdown_fallback = [
        Arc::new(AudioClip::synth_chime(sample_rate, &[880.0], 0.28)),
        Arc::new(AudioClip::synth_chime(sample_rate, &[440.0], 0.28)),
        Arc::new(AudioClip::synth_chime(sample_rate, &[440.0], 0.28)),
        Arc::new(AudioClip::synth_chime(sample_rate, &[440.0], 0.28)),
    ];
    let mut dogring = load_dir_wavs(&game_root.join("Audio/Cars/Effects/Dogring"), 6);
    if dogring.is_empty() {
        dogring = load_dat_dir_clips(dat, "cars/effects/dogring", ".wav", 6);
    }
    let bov = load_dir_wavs(&game_root.join("Audio/Cars/Effects/Blowoff"), 4);
    let bangs = load_dir_wavs(&game_root.join("Audio/Cars/Effects/PopsNew"), 6);

    let mut impacts_hard = load_dat_dir_clips(dat, "impact/hard", ".wav", 8);
    if impacts_hard.is_empty() {
        impacts_hard = load_dir_wavs(&game_root.join("Audio/Impact/Hard"), 8);
    }
    let mut impacts_wood = load_dat_dir_clips(dat, "impact/branch", ".wav", 6);
    if impacts_wood.is_empty() {
        impacts_wood = load_dir_wavs(&game_root.join("Audio/Impact/Branch"), 6);
    }
    let mut impacts_panel = load_dat_dir_clips(dat, "impact/metal", ".wav", 6);
    if impacts_panel.is_empty() {
        impacts_panel = load_dat_dir_clips(dat, "impact/addon", ".wav", 6);
    }
    let mut impacts_soft = load_dat_dir_clips(dat, "impact/bush", ".wav", 6);
    if impacts_soft.is_empty() {
        impacts_soft = load_dir_wavs(&game_root.join("Audio/Impact/Bush"), 6);
    }
    let wiper_up = load_dat_clip(dat, "cars/effects/wiperup.wav");
    let wiper_down = load_dat_clip(dat, "cars/effects/wiperdwn.wav");
    let wiper_eng = load_dat_clip(dat, "cars/effects/wipereng.wav");
    let water_splash = load_clip_opt(&game_root.join("Audio/Surfaces/Skid/skidwater.wav"))
        .or_else(|| load_dat_clip(dat, "surfaces/normal/water.wav"));
    let crowd_cheer = load_dat_clip(dat, "ambient/crowd.wav")
        .or_else(|| load_clip_opt(&game_root.join("Audio/Ambient/crowd.wav")));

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

    SoundEffectBank {
        countdown,
        countdown_fallback,
        dogring,
        bov,
        bangs,
        impacts_hard,
        impacts_wood,
        impacts_panel,
        impacts_soft,
        wiper_up,
        wiper_down,
        wiper_eng,
        water_splash,
        crowd_cheer,
        ui_cursor_up,
        ui_cursor_down,
        ui_confirm,
        ui_back,
        ui_error,
        split_chime: Arc::new(AudioClip::synth_chime(sample_rate, &[660.0, 990.0], 0.28)),
        finish_chime: Arc::new(AudioClip::synth_chime(
            sample_rate,
            &[523.25, 659.25, 783.99, 1046.5],
            0.55,
        )),
        warning_chime: Arc::new(AudioClip::synth_chime(sample_rate, &[220.0, 311.1], 0.35)),
    }
}

/// Zero-alloc fixed-stack-chunk converter from `MixerState` into `i16` output buffer (RT-safe).
pub fn mix_into_i16_zero_alloc(mixer: &mut MixerState, data: &mut [i16], channels: usize) {
    if channels == 0 {
        data.fill(0);
        return;
    }
    const STACK_SAMPLES: usize = 512;
    let frames_per_chunk = (STACK_SAMPLES / channels).max(1);
    let chunk_samples = frames_per_chunk * channels;
    let mut stack_buf = [0.0f32; STACK_SAMPLES];

    let mut offset = 0usize;
    while offset < data.len() {
        let rem = data.len() - offset;
        let n = if rem >= chunk_samples && chunk_samples <= STACK_SAMPLES {
            chunk_samples
        } else if rem <= STACK_SAMPLES {
            rem
        } else {
            // Channels > 512 edge case: mix one stereo pair safely.
            STACK_SAMPLES
        };
        let slice = &mut stack_buf[..n];
        mixer.mix_interleaved(slice, channels);
        for (dst, &src) in data[offset..offset + n].iter_mut().zip(slice.iter()) {
            let clamped = if src.is_finite() {
                src.clamp(-1.0, 1.0)
            } else {
                0.0
            };
            *dst = (clamped * f32::from(i16::MAX)).round() as i16;
        }
        offset += n;
    }
}

/// Zero-alloc fixed-stack-chunk converter from `MixerState` into `u16` output buffer (RT-safe).
pub fn mix_into_u16_zero_alloc(mixer: &mut MixerState, data: &mut [u16], channels: usize) {
    if channels == 0 {
        data.fill(u16::MAX / 2);
        return;
    }
    const STACK_SAMPLES: usize = 512;
    let frames_per_chunk = (STACK_SAMPLES / channels).max(1);
    let chunk_samples = frames_per_chunk * channels;
    let mut stack_buf = [0.0f32; STACK_SAMPLES];

    let mut offset = 0usize;
    while offset < data.len() {
        let rem = data.len() - offset;
        let n = if rem >= chunk_samples && chunk_samples <= STACK_SAMPLES {
            chunk_samples
        } else if rem <= STACK_SAMPLES {
            rem
        } else {
            STACK_SAMPLES
        };
        let slice = &mut stack_buf[..n];
        mixer.mix_interleaved(slice, channels);
        for (dst, &src) in data[offset..offset + n].iter_mut().zip(slice.iter()) {
            let clamped = if src.is_finite() {
                src.clamp(-1.0, 1.0)
            } else {
                0.0
            };
            *dst = ((clamped * 0.5 + 0.5) * f32::from(u16::MAX)).round() as u16;
        }
        offset += n;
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

fn open_cpal_stream(
    mut mixer: MixerState,
    shared_params: Arc<AtomicVehicleParams>,
    mailbox: Arc<AudioMailbox>,
) -> std::result::Result<(Stream, u32), (AudioError, Box<MixerState>)> {
    let host = cpal::default_host();
    let Some(device) = host.default_output_device() else {
        return Err((
            AudioError::Device("no default output device".to_string()),
            Box::new(mixer),
        ));
    };
    let supported = match device.default_output_config() {
        Ok(cfg) => cfg,
        Err(e) => return Err((AudioError::Device(e.to_string()), Box::new(mixer))),
    };
    let sample_rate = supported.sample_rate().0;
    let channels = usize::from(supported.channels());
    let sample_format = supported.sample_format();
    let config: cpal::StreamConfig = supported.into();

    // Pre-prepare ALL DSP chains & delay lines at the negotiated rate BEFORE starting the stream!
    mixer.prepare(sample_rate as f32);

    // Hold `MixerState` in an `Arc<Mutex<_>>` so that if `build_output_stream` or `stream.play`
    // fails, dropping the failed stream releases the closure and `Arc::try_unwrap` hands back the
    // exact prepared `MixerState` with zero loss of FMOD/ENG bank or ambient clips.
    let mixer_arc = Arc::new(Mutex::new(mixer));
    // Pre-initialize lazy Mutex OnceBox off the RT thread before handing to cpal callback.
    drop(mixer_arc.lock());
    let cb_mixer = Arc::clone(&mixer_arc);
    let err_fn = |err| eprintln!("cpal audio stream error: {err}");

    let stream_res = match sample_format {
        SampleFormat::F32 => device.build_output_stream(
            &config,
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
        ),
        SampleFormat::I16 => device.build_output_stream(
            &config,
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
        ),
        SampleFormat::U16 => device.build_output_stream(
            &config,
            move |data: &mut [u16], _| {
                if let Ok(mut m) = cb_mixer.try_lock() {
                    sync_mixer_inputs(&mut m, &shared_params, &mailbox);
                    mix_into_u16_zero_alloc(&mut m, data, channels);
                } else {
                    data.fill(u16::MAX / 2);
                }
            },
            err_fn,
            None,
        ),
        other => {
            drop(cb_mixer);
            return recover_mixer_on_stream_error(
                mixer_arc,
                Err::<(Stream, u32), _>(format!("unsupported cpal sample format {other:?}")),
            );
        }
    };

    let stream = match stream_res {
        Ok(s) => s,
        Err(e) => return recover_mixer_on_stream_error(mixer_arc, Err(e)),
    };

    if let Err(e) = stream.play() {
        drop(stream);
        return recover_mixer_on_stream_error(mixer_arc, Err(e));
    }
    Ok((stream, sample_rate))
}
