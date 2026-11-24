//! Native cross-platform real-time rally audio engine (`cpal` + pure-Rust WAV/OGG/ENGI/FSB5).
//!
//! Combines:
//! - Multi-RPM on/off-load `.eng` engine sound banks from `audio.dat` (plus `AudioFMOD/*.bank` indexing)
//! - Continuous road rolling (`Audio/Surfaces/Normal/*.wav`) and tyre scrub (`Audio/Surfaces/Skid/*.wav`)
//! - Mechanical one-shots (`Dogring`, `BlowOffValve`, `Bang`/`PopsNew`, `Impact/Shatter`)
//! - Start countdown cues (`Audio/Game/{Three,Two,One,Go}.wav`)
//! - Sequential RSF co-driver `.ogg` pacenote voice clips (`Plugins/PaceNote/sounds/...`)
//!
//! Real-time thread safety:
//! - In live output mode, [`MixerState`] is owned exclusively by the `cpal` audio callback thread.
//! - Continuous vehicle parameters travel lock-free via [`AtomicVehicleParams`] (no mutex contention).
//! - Discrete one-shot / co-driver triggers travel through a small command queue drained with
//!   `try_lock()` so the audio callback **never** blocks or drops/zero-fills a buffer.

pub mod decoder;
pub mod dsp;
pub mod engine_synth;
pub mod fmod_synth;
pub mod mixer;

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU8, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{SampleFormat, Stream};
use rbr_formats::dat::DatArchive;
use rbr_formats::ini::SoundMusicConfig;
use rbr_gameplay::StageEvent;
use rbr_physics::{CarInputs, SurfaceType, VehicleState};
use thiserror::Error;

pub use decoder::{AudioClip, decode_ogg, decode_wav, load_audio_file};
pub use dsp::{BusDspChain, ProceduralRainSynth};
pub use engine_synth::{EngineSynth, FmodBankSummary};
pub use fmod_synth::{FmodBankSynth, FmodOneShotBank};
pub use mixer::{
    AmbientAudioClips, AudioVehicleParams, MixerState, MusicMode, SurfaceAudioClass, UiSfxKind,
};

/// Physical material classification for chassis impact one-shot selection from `audio.dat`
/// (`Impact/{Heavy,Medium,Soft,SoftMet,Branch,Offroad,Shatter,Glass}`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImpactAudioKind {
    HardWall,
    WoodFence,
    SoftBank,
    PanelDetach,
}

#[derive(Debug, Error)]
pub enum AudioError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("audio decode error: {0}")]
    Decode(String),
    #[error("audio device error: {0}")]
    Device(String),
}

pub type Result<T> = std::result::Result<T, AudioError>;

/// Lock-free atomic transport for continuous per-frame vehicle parameters.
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
    surface_class: AtomicU8,
    interior_view: AtomicBool,
    music_mode: AtomicU8,
    vehicle_paused: AtomicBool,
    master_volume: AtomicU32,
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
            surface_class: AtomicU8::new(init.surface_class as u8),
            interior_view: AtomicBool::new(init.interior_view),
            music_mode: AtomicU8::new(init.music_mode as u8),
            vehicle_paused: AtomicBool::new(init.vehicle_paused),
            master_volume: AtomicU32::new(init.master_volume.to_bits()),
        }
    }

    fn store(&self, p: AudioVehicleParams) {
        self.engine_rpm
            .store(p.engine_rpm.to_bits(), Ordering::Relaxed);
        self.throttle.store(p.throttle.to_bits(), Ordering::Relaxed);
        self.brake.store(p.brake.to_bits(), Ordering::Relaxed);
        self.speed_mps
            .store(p.speed_mps.to_bits(), Ordering::Relaxed);
        self.boost_norm
            .store(p.boost_norm.to_bits(), Ordering::Relaxed);
        self.wheel_speed_kmh
            .store(p.wheel_speed_kmh.to_bits(), Ordering::Relaxed);
        self.gear_idx.store(p.gear_idx, Ordering::Relaxed);
        self.camera_distance_m
            .store(p.camera_distance_m.to_bits(), Ordering::Relaxed);
        self.camera_cone_deg
            .store(p.camera_cone_deg.to_bits(), Ordering::Relaxed);
        self.tyre_slip
            .store(p.tyre_slip.to_bits(), Ordering::Relaxed);
        self.grounded_ratio
            .store(p.grounded_ratio.to_bits(), Ordering::Relaxed);
        self.scrape_intensity
            .store(p.scrape_intensity.to_bits(), Ordering::Relaxed);
        self.water_depth
            .store(p.water_depth.to_bits(), Ordering::Relaxed);
        self.road_wetness
            .store(p.road_wetness.to_bits(), Ordering::Relaxed);
        self.rain_intensity
            .store(p.rain_intensity.to_bits(), Ordering::Relaxed);
        self.wind_ambient
            .store(p.wind_ambient.to_bits(), Ordering::Relaxed);
        self.crowd_level
            .store(p.crowd_level.to_bits(), Ordering::Relaxed);
        self.gravel_debris_rate
            .store(p.gravel_debris_rate.to_bits(), Ordering::Relaxed);
        self.wall_reflection_l
            .store(p.wall_reflection_l.to_bits(), Ordering::Relaxed);
        self.wall_reflection_r
            .store(p.wall_reflection_r.to_bits(), Ordering::Relaxed);
        self.doppler_ratio
            .store(p.doppler_ratio.to_bits(), Ordering::Relaxed);
        self.surface_class
            .store(p.surface_class as u8, Ordering::Relaxed);
        self.interior_view
            .store(p.interior_view, Ordering::Relaxed);
        self.music_mode.store(p.music_mode as u8, Ordering::Relaxed);
        self.vehicle_paused
            .store(p.vehicle_paused, Ordering::Relaxed);
        self.master_volume
            .store(p.master_volume.to_bits(), Ordering::Relaxed);
    }

    fn set_master_volume(&self, vol: f32) {
        self.master_volume.store(vol.to_bits(), Ordering::Relaxed);
    }

    fn set_music_mode(&self, mode: MusicMode) {
        self.music_mode.store(mode as u8, Ordering::Relaxed);
    }

    fn set_vehicle_paused(&self, paused: bool) {
        self.vehicle_paused.store(paused, Ordering::Relaxed);
    }

    fn load(&self) -> AudioVehicleParams {
        let surface_class = match self.surface_class.load(Ordering::Relaxed) {
            0 => SurfaceAudioClass::Tarmac,
            2 => SurfaceAudioClass::Snow,
            _ => SurfaceAudioClass::Gravel,
        };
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
            surface_class,
            interior_view: self.interior_view.load(Ordering::Relaxed),
            music_mode,
            vehicle_paused: self.vehicle_paused.load(Ordering::Relaxed),
            master_volume: f32::from_bits(self.master_volume.load(Ordering::Relaxed)),
        }
    }
}

enum AudioCommand {
    PlayOneShot {
        clip: Arc<AudioClip>,
        gain: f32,
        pitch: f32,
        pan: f32,
    },
    EnqueueCodriver(Vec<Arc<AudioClip>>),
    ClearCodriver,
}

fn sync_mixer_inputs(
    mixer: &mut MixerState,
    params: &AtomicVehicleParams,
    commands: &Mutex<Vec<AudioCommand>>,
) {
    mixer.set_params(params.load());
    if let Ok(mut q) = commands.try_lock() {
        for cmd in q.drain(..) {
            match cmd {
                AudioCommand::PlayOneShot {
                    clip,
                    gain,
                    pitch,
                    pan,
                } => {
                    mixer.play_one_shot_panned(clip, gain, pitch, pan);
                }
                AudioCommand::EnqueueCodriver(clips) => {
                    mixer.enqueue_codriver_clips(clips);
                }
                AudioCommand::ClearCodriver => {
                    mixer.clear_codriver_queue();
                }
            }
        }
    }
}

struct SfxBank {
    countdown: [Option<Arc<AudioClip>>; 4], // [Go, One, Two, Three]
    dogring: Vec<Arc<AudioClip>>,
    bov: Vec<Arc<AudioClip>>,
    bangs: Vec<Arc<AudioClip>>,
    impacts_heavy: Vec<Arc<AudioClip>>,
    impacts_medium: Vec<Arc<AudioClip>>,
    impacts_soft: Vec<Arc<AudioClip>>,
    impacts_branch: Vec<Arc<AudioClip>>,
    impacts_offroad: Vec<Arc<AudioClip>>,
    impacts_shatter: Vec<Arc<AudioClip>>,
    wiper_up: Option<Arc<AudioClip>>,
    wiper_down: Option<Arc<AudioClip>>,
    wiper_eng: Option<Arc<AudioClip>>,
    water_splash: Option<Arc<AudioClip>>,
    crowd_cheer: Option<Arc<AudioClip>>,
    ui_cursor_up: Arc<AudioClip>,
    ui_cursor_down: Arc<AudioClip>,
    ui_confirm: Arc<AudioClip>,
    ui_back: Arc<AudioClip>,
    ui_error: Arc<AudioClip>,
    split_chime: Arc<AudioClip>,
    finish_chime: Arc<AudioClip>,
    warning_chime: Arc<AudioClip>,
}

/// Top-level native rally audio engine owning the `cpal` output stream (if non-headless),
/// preloaded WAV SFX, cached co-driver `.ogg` voice clips, and real-time mixer.
pub struct AudioEngine {
    shared_params: Arc<AtomicVehicleParams>,
    commands: Arc<Mutex<Vec<AudioCommand>>>,
    /// Only populated in headless mode (or if hardware audio failed) for [`Self::mix_offline`].
    headless_mixer: Option<Mutex<MixerState>>,
    _stream: Option<Stream>,
    sfx: SfxBank,
    fmod_oneshots: Option<FmodOneShotBank>,
    last_interior_view: bool,
    rain_intensity: f32,
    wind_ambient: f32,
    crowd_level: f32,
    wall_reflection_l: f32,
    wall_reflection_r: f32,
    doppler_ratio: f32,
    music_mode: MusicMode,
    vehicle_paused: bool,
    muted: bool,
    prev_water_depth: f32,
    prev_broken_props: u32,
    codriver_cache: HashMap<PathBuf, Arc<AudioClip>>,
    rng_counter: usize,
    pub sample_rate: u32,
    pub output_active: bool,
    pub engine_bank_label: String,
    pub fmod_bank: Option<FmodBankSummary>,
}

impl AudioEngine {
    /// Initializes the audio engine from `game_root` for `car_name`.
    ///
    /// When `headless` is `true` (or if no host audio device is available), the mixer initializes
    /// cleanly at 48 kHz without opening a hardware stream so headless tests & CI never fail.
    #[must_use]
    pub fn new(game_root: &Path, car_name: &str, headless: bool) -> Self {
        let (engine, fmod_oneshots) = EngineSynth::load_for_car_with_oneshots(game_root, car_name);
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

        // Parse `audio.dat` once for spatial impact, gravel ping, scrape, wiper, wind & crowd pools.
        let dat_blob = std::fs::read(game_root.join("audio.dat")).ok();
        let dat_arc = dat_blob
            .as_deref()
            .and_then(|b| DatArchive::parse(b).ok());
        let dat_pair = dat_blob.as_deref().zip(dat_arc.as_ref());

        let ambient_clips = load_ambient_clips(game_root, dat_pair);

        let mut chosen_sr = 48_000u32;
        let shared_params = Arc::new(AtomicVehicleParams::new(AudioVehicleParams::default()));
        let commands = Arc::new(Mutex::new(Vec::with_capacity(24)));
        let mixer = MixerState::new(chosen_sr as f32, engine, normal_clips, skid_clips)
            .with_ambient_clips(ambient_clips);

        let mut stream_opt = None;
        let mut output_active = false;
        let mut headless_mixer = None;

        if headless {
            headless_mixer = Some(Mutex::new(mixer));
        } else {
            match open_cpal_stream(mixer, Arc::clone(&shared_params), Arc::clone(&commands)) {
                Ok((stream, sr)) => {
                    chosen_sr = sr;
                    stream_opt = Some(stream);
                    output_active = true;
                }
                Err((err, fallback_mixer)) => {
                    eprintln!("Audio output unavailable ({err}); running in silent headless mode");
                    headless_mixer = Some(Mutex::new(*fallback_mixer));
                }
            }
        }

        let sfx = load_sfx_bank(game_root, dat_pair, chosen_sr);

        Self {
            shared_params,
            commands,
            headless_mixer,
            _stream: stream_opt,
            sfx,
            fmod_oneshots,
            last_interior_view: false,
            rain_intensity: 0.0,
            wind_ambient: 0.15,
            crowd_level: 0.0,
            wall_reflection_l: 0.0,
            wall_reflection_r: 0.0,
            doppler_ratio: 1.0,
            music_mode: MusicMode::Off,
            vehicle_paused: false,
            muted: false,
            prev_water_depth: 0.0,
            prev_broken_props: 0,
            codriver_cache: HashMap::new(),
            rng_counter: 0,
            sample_rate: chosen_sr,
            output_active,
            engine_bank_label,
            fmod_bank,
        }
    }

    /// Sets weather & stage environment ambience intensities (`rain_intensity`, `wind_ambient`,
    /// `crowd_level` in `0.0..=1.0`).
    pub fn set_environment_audio(&mut self, rain_intensity: f32, wind_ambient: f32, crowd_level: f32) {
        self.rain_intensity = rain_intensity.clamp(0.0, 1.0);
        self.wind_ambient = wind_ambient.clamp(0.0, 1.0);
        self.crowd_level = crowd_level.clamp(0.0, 1.0);
    }

    /// Updates trackside wall reflection proximity (`0.0..=1.0` L/R; `RBR!0x004b1bc0`) and live
    /// trackside TV camera Doppler pitch multiplier (`0.78..=1.28`).
    pub fn set_spatial_acoustics(
        &mut self,
        wall_reflection_l: f32,
        wall_reflection_r: f32,
        doppler_ratio: f32,
    ) {
        self.wall_reflection_l = wall_reflection_l.clamp(0.0, 1.0);
        self.wall_reflection_r = wall_reflection_r.clamp(0.0, 1.0);
        self.doppler_ratio = doppler_ratio.clamp(0.78, 1.28);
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

    /// Plays one of RBR's retail `Audio/Frontend/*.wav` UI navigation sounds.
    pub fn play_ui_sfx(&mut self, kind: UiSfxKind) {
        let clip = match kind {
            UiSfxKind::CursorUp => Arc::clone(&self.sfx.ui_cursor_up),
            UiSfxKind::CursorDown => Arc::clone(&self.sfx.ui_cursor_down),
            UiSfxKind::Confirm => Arc::clone(&self.sfx.ui_confirm),
            UiSfxKind::Back => Arc::clone(&self.sfx.ui_back),
            UiSfxKind::Error => Arc::clone(&self.sfx.ui_error),
        };
        self.play_one_shot(clip, 0.52, 1.0);
    }

    /// Triggers a stereo-panned chassis/prop impact sound selected from authentic `audio.dat`
    /// `Impact/{Heavy,Medium,Soft,SoftMet,Branch,Offroad,Shatter,Glass}` pools.
    pub fn trigger_impact(&mut self, intensity: f32, kind: ImpactAudioKind, pan: f32) {
        let inten = intensity.clamp(0.15, 1.0);
        let pitch = 0.90 + ((self.rng_counter % 7) as f32) * 0.03;
        match kind {
            ImpactAudioKind::WoodFence => {
                if !self.sfx.impacts_branch.is_empty() {
                    let idx = self.next_idx(self.sfx.impacts_branch.len());
                    let clip = Arc::clone(&self.sfx.impacts_branch[idx]);
                    self.play_one_shot_panned(clip, 0.72 * inten, pitch, pan);
                }
            }
            ImpactAudioKind::SoftBank => {
                if !self.sfx.impacts_offroad.is_empty() {
                    let idx = self.next_idx(self.sfx.impacts_offroad.len());
                    let clip = Arc::clone(&self.sfx.impacts_offroad[idx]);
                    self.play_one_shot_panned(clip, 0.62 * inten, pitch, pan);
                }
            }
            ImpactAudioKind::PanelDetach => {
                if !self.sfx.impacts_shatter.is_empty() {
                    let idx = self.next_idx(self.sfx.impacts_shatter.len());
                    let clip = Arc::clone(&self.sfx.impacts_shatter[idx]);
                    self.play_one_shot_panned(clip, 0.78 * inten, pitch, pan);
                }
                if !self.sfx.impacts_soft.is_empty() {
                    let idx = self.next_idx(self.sfx.impacts_soft.len());
                    let clip = Arc::clone(&self.sfx.impacts_soft[idx]);
                    self.play_one_shot_panned(clip, 0.55 * inten, pitch * 1.05, pan);
                }
            }
            ImpactAudioKind::HardWall => {
                let tier = if inten >= 0.70 && !self.sfx.impacts_heavy.is_empty() {
                    0u8
                } else if inten >= 0.35 && !self.sfx.impacts_medium.is_empty() {
                    1u8
                } else if !self.sfx.impacts_soft.is_empty() {
                    2u8
                } else {
                    3u8
                };
                let len = match tier {
                    0 => self.sfx.impacts_heavy.len(),
                    1 => self.sfx.impacts_medium.len(),
                    2 => self.sfx.impacts_soft.len(),
                    _ => self.sfx.impacts_shatter.len(),
                };
                if len > 0 {
                    let idx = self.next_idx(len);
                    let clip = match tier {
                        0 => Arc::clone(&self.sfx.impacts_heavy[idx]),
                        1 => Arc::clone(&self.sfx.impacts_medium[idx]),
                        2 => Arc::clone(&self.sfx.impacts_soft[idx]),
                        _ => Arc::clone(&self.sfx.impacts_shatter[idx]),
                    };
                    self.play_one_shot_panned(clip, 0.72 * inten, pitch, pan);
                }
                if inten >= 0.65 && !self.sfx.impacts_shatter.is_empty() {
                    let idx = self.next_idx(self.sfx.impacts_shatter.len());
                    let clip = Arc::clone(&self.sfx.impacts_shatter[idx]);
                    self.play_one_shot_panned(clip, 0.52 * inten, 1.0, pan);
                }
            }
        }
    }

    /// Triggers authentic wiper motor + up/down swish (`RBR!0x004ad490`: `CAR::WIPER`).
    ///
    /// Provenance: rbr_sse_non4gb:0x004ad490
    pub fn trigger_wiper_stroke(&mut self, moving_up: bool) {
        let gain_scale = if self.last_interior_view { 1.0 } else { 0.35 };
        if let Some(eng) = &self.sfx.wiper_eng {
            self.play_one_shot_panned(Arc::clone(eng), 0.14 * gain_scale, 1.0, -0.15);
        }
        let swish = if moving_up {
            self.sfx.wiper_up.as_ref()
        } else {
            self.sfx.wiper_down.as_ref()
        };
        if let Some(clip) = swish {
            self.play_one_shot_panned(Arc::clone(clip), 0.24 * gain_scale, 1.0, 0.0);
        }
    }

    /// Triggers a water splash burst when entering a `.col` water volume at speed.
    pub fn trigger_water_splash(&mut self, intensity: f32) {
        if let Some(clip) = &self.sfx.water_splash {
            self.play_one_shot_panned(
                Arc::clone(clip),
                0.68 * intensity.clamp(0.2, 1.0),
                0.95,
                0.0,
            );
        }
    }

    /// Triggers a brief trackside spectator crowd cheer (`Ambient/crowd.wav`).
    pub fn trigger_crowd_cheer(&mut self, gain: f32) {
        if let Some(clip) = &self.sfx.crowd_cheer {
            self.play_one_shot_panned(Arc::clone(clip), 0.45 * gain.clamp(0.1, 1.0), 1.0, 0.0);
        }
    }

    /// Updates continuous vehicle audio parameters (engine RPM, throttle load, turbo boost,
    /// transmission wheel speed, gear, surface roll/skid) lock-free so the real-time audio
    /// callback can never be blocked.
    pub fn update_vehicle(
        &mut self,
        vehicle: &VehicleState,
        inputs: &CarInputs,
        surface_type: SurfaceType,
        interior_view: bool,
    ) {
        let cam_dist = if interior_view { 0.5 } else { 4.5 };
        let cam_cone = if interior_view { 0.0 } else { 165.0 };
        self.update_vehicle_with_camera(vehicle, inputs, surface_type, interior_view, cam_dist, cam_cone);
    }

    /// Updates continuous vehicle audio parameters along with live 3D camera distance (m) and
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
        self.last_interior_view = interior_view;
        let mut grounded = 0usize;
        let mut slip_sum = 0.0f32;
        let mut wheel_omega_sum = 0.0f32;
        for w in &vehicle.wheels {
            wheel_omega_sum += w.angular_velocity.abs();
            if w.grounded {
                grounded += 1;
                let s = (w.slip_ratio.abs() * 1.4 + w.slip_angle.abs() * 2.2).clamp(0.0, 1.5);
                slip_sum += s;
            }
        }
        let grounded_ratio = grounded as f32 / 4.0;
        let avg_slip = if grounded > 0 {
            ((slip_sum / grounded as f32) - 0.14).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let speed_mps = vehicle.linear_vel_phys.length();
        // Keep skid quiet when nearly stationary.
        let tyre_slip = avg_slip * (speed_mps / 4.5).clamp(0.0, 1.0);
        let wheel_speed_kmh = ((wheel_omega_sum * 0.25) * 0.31 * 3.6).max(speed_mps * 3.6);
        let boost_norm = vehicle
            .turbo_spool
            .max((vehicle.boost_bar / 2.2).clamp(0.0, 1.0))
            .clamp(0.0, 1.0);

        let water_depth = (vehicle.water_depth_m / 0.45).clamp(0.0, 1.0);
        if water_depth > 0.12 && self.prev_water_depth <= 0.08 && speed_mps > 3.5 {
            self.trigger_water_splash((speed_mps / 18.0).clamp(0.3, 1.0));
        }
        self.prev_water_depth = water_depth;

        if vehicle.broken_props_count > self.prev_broken_props {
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
            self.prev_broken_props = vehicle.broken_props_count;
        }

        let scrape_intensity = if vehicle.body_contact_count > 0 && speed_mps > 1.5 {
            ((speed_mps - 1.5) / 16.0).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let surf_class = SurfaceAudioClass::from_surface_type(surface_type);
        let gravel_debris_rate = if matches!(surf_class, SurfaceAudioClass::Gravel) && grounded > 0
        {
            (((speed_mps - 3.0) / 26.0).clamp(0.0, 1.0) * (0.45 + tyre_slip * 0.85)).clamp(0.0, 1.0)
        } else {
            0.0
        };

        self.shared_params.store(AudioVehicleParams {
            engine_rpm: vehicle.engine_rpm,
            throttle: inputs.throttle,
            brake: inputs.brake.clamp(0.0, 1.0),
            speed_mps,
            boost_norm,
            wheel_speed_kmh,
            gear_idx: vehicle.gear_idx as i32,
            camera_distance_m: camera_distance_m.clamp(0.0, 1500.0),
            camera_cone_deg: camera_cone_deg.clamp(0.0, 180.0),
            tyre_slip,
            grounded_ratio,
            scrape_intensity,
            water_depth,
            road_wetness: vehicle.road_wetness,
            rain_intensity: self.rain_intensity,
            wind_ambient: self.wind_ambient,
            crowd_level: self.crowd_level,
            gravel_debris_rate,
            wall_reflection_l: self.wall_reflection_l,
            wall_reflection_r: self.wall_reflection_r,
            doppler_ratio: self.doppler_ratio,
            surface_class: surf_class,
            interior_view,
            music_mode: self.music_mode,
            vehicle_paused: self.vehicle_paused,
            master_volume: if self.muted { 0.0 } else { 0.85 },
        });
    }

    /// Updates continuous engine and tyre roll audio from a recorded replay frame.
    pub fn update_replay(
        &mut self,
        engine_rpm: f32,
        throttle: f32,
        speed_mps: f32,
        interior_view: bool,
        paused: bool,
    ) {
        self.last_interior_view = interior_view;
        self.shared_params.store(AudioVehicleParams {
            engine_rpm,
            throttle,
            brake: 0.0,
            speed_mps,
            boost_norm: ((engine_rpm - 3200.0) / 4200.0).clamp(0.0, 1.0) * throttle.clamp(0.0, 1.0),
            wheel_speed_kmh: speed_mps * 3.6,
            gear_idx: 2,
            camera_distance_m: if interior_view { 0.5 } else { 4.5 },
            camera_cone_deg: if interior_view { 0.0 } else { 165.0 },
            tyre_slip: 0.0,
            grounded_ratio: 1.0,
            scrape_intensity: 0.0,
            water_depth: 0.0,
            road_wetness: 0.0,
            rain_intensity: self.rain_intensity,
            wind_ambient: self.wind_ambient,
            crowd_level: self.crowd_level,
            gravel_debris_rate: 0.0,
            wall_reflection_l: self.wall_reflection_l,
            wall_reflection_r: self.wall_reflection_r,
            doppler_ratio: self.doppler_ratio,
            surface_class: SurfaceAudioClass::Tarmac,
            interior_view,
            music_mode: self.music_mode,
            vehicle_paused: paused,
            master_volume: if self.muted { 0.0 } else { 0.80 },
        });
    }

    /// Dispatches discrete stage gameplay & mechanical events into one-shot SFX and co-driver voice clips.
    pub fn handle_stage_events(&mut self, events: &[StageEvent]) {
        for ev in events {
            match ev {
                StageEvent::CountdownBeep(digit) => {
                    let idx = usize::from(*digit).min(3);
                    if let Some(clip) = &self.sfx.countdown[idx] {
                        self.play_one_shot(Arc::clone(clip), 0.78, 1.0);
                    } else {
                        let freq = if *digit == 0 { 880.0 } else { 440.0 };
                        let beep = Arc::new(AudioClip::synth_chime(self.sample_rate, &[freq], 0.28));
                        self.play_one_shot(beep, 0.7, 1.0);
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
                    let mut decoded = Vec::with_capacity(clips.len());
                    for path in clips {
                        if let Some(c) = self.load_or_cache_codriver(path) {
                            decoded.push(c);
                        }
                    }
                    if !decoded.is_empty()
                        && let Ok(mut q) = self.commands.lock()
                    {
                        q.push(AudioCommand::EnqueueCodriver(decoded));
                    }
                }
                StageEvent::GearChanged { .. } => {
                    if let Some((clip, gain)) = self.pick_fmod_oneshot(|o, int| {
                        select_view_pool(&o.gear_int, &o.gear_ext, int)
                    }) {
                        self.play_one_shot(clip, gain, 1.0);
                    } else if !self.sfx.dogring.is_empty() {
                        let idx = self.next_idx(self.sfx.dogring.len());
                        let clip = Arc::clone(&self.sfx.dogring[idx]);
                        self.play_one_shot(clip, 0.45, 1.0);
                    }
                }
                StageEvent::TurboBlowOff { intensity } => {
                    if let Some((clip, gain)) = self.pick_fmod_oneshot(|o, int| {
                        select_view_pool(&o.blowoff_int, &o.blowoff_ext, int)
                    }) {
                        self.play_one_shot(clip, gain * intensity.clamp(0.3, 1.0), 1.0);
                    } else if !self.sfx.bov.is_empty() {
                        let idx = self.next_idx(self.sfx.bov.len());
                        let clip = Arc::clone(&self.sfx.bov[idx]);
                        self.play_one_shot(clip, 0.42 * intensity.clamp(0.3, 1.0), 1.0);
                    }
                }
                StageEvent::ExhaustBackfire { intensity } => {
                    if let Some((clip, gain)) = self.pick_fmod_oneshot(|o, int| {
                        select_view_pool(&o.backfire_int, &o.backfire_ext, int)
                    }) {
                        self.play_one_shot(clip, gain * intensity.clamp(0.3, 1.0), 1.0);
                    } else if !self.sfx.bangs.is_empty() {
                        let idx = self.next_idx(self.sfx.bangs.len());
                        let clip = Arc::clone(&self.sfx.bangs[idx]);
                        self.play_one_shot(clip, 0.55 * intensity.clamp(0.3, 1.0), 1.0);
                    }
                }
                StageEvent::ChassisImpact { intensity } => {
                    self.trigger_impact(*intensity, ImpactAudioKind::HardWall, 0.0);
                }
            }
        }
    }

    /// Clears any queued co-driver clips (e.g. on full stage restart).
    pub fn reset_stage_audio(&mut self) {
        self.prev_water_depth = 0.0;
        self.prev_broken_props = 0;
        if let Ok(mut q) = self.commands.lock() {
            q.push(AudioCommand::ClearCodriver);
        }
    }

    /// Smoothly mutes or unmutes the real-time mixer output lock-free.
    pub fn set_muted(&mut self, muted: bool) {
        self.muted = muted;
        self.shared_params
            .set_master_volume(if muted { 0.0 } else { 0.85 });
    }

    /// Renders `stereo_frames` of interleaved stereo `f32` PCM offline (for deterministic verification tests).
    #[must_use]
    pub fn mix_offline(&self, stereo_frames: usize) -> Vec<f32> {
        let mut buf = vec![0.0f32; stereo_frames * 2];
        if let Some(m_lock) = &self.headless_mixer
            && let Ok(mut m) = m_lock.lock()
        {
            sync_mixer_inputs(&mut m, &self.shared_params, &self.commands);
            m.mix_interleaved(&mut buf, 2);
        }
        buf
    }

    fn play_one_shot(&self, clip: Arc<AudioClip>, gain: f32, pitch: f32) {
        self.play_one_shot_panned(clip, gain, pitch, 0.0);
    }

    fn play_one_shot_panned(&self, clip: Arc<AudioClip>, gain: f32, pitch: f32, pan: f32) {
        if let Ok(mut q) = self.commands.lock() {
            q.push(AudioCommand::PlayOneShot {
                clip,
                gain,
                pitch,
                pan,
            });
        }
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

    fn pick_fmod_oneshot(&mut self, select: OneShotPoolSelector) -> Option<(Arc<AudioClip>, f32)> {
        let len = self
            .fmod_oneshots
            .as_ref()
            .map(|o| select(o, self.last_interior_view).len())?;
        if len == 0 {
            return None;
        }
        let idx = self.next_idx(len);
        let pool = select(self.fmod_oneshots.as_ref()?, self.last_interior_view);
        let (clip, gain) = &pool[idx];
        Some((Arc::clone(clip), *gain))
    }
}

type OneShotPoolSelector = fn(&FmodOneShotBank, bool) -> &[(Arc<AudioClip>, f32)];

fn select_view_pool<'a>(
    int_pool: &'a [(Arc<AudioClip>, f32)],
    ext_pool: &'a [(Arc<AudioClip>, f32)],
    interior: bool,
) -> &'a [(Arc<AudioClip>, f32)] {
    if interior && !int_pool.is_empty() {
        int_pool
    } else if !interior && !ext_pool.is_empty() {
        ext_pool
    } else if !int_pool.is_empty() {
        int_pool
    } else {
        ext_pool
    }
}

fn load_clip_opt(path: &Path) -> Option<Arc<AudioClip>> {
    load_audio_file(path).ok().map(Arc::new)
}

fn load_wav_dir(dir: &Path, limit: usize) -> Vec<Arc<AudioClip>> {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut paths: Vec<PathBuf> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("wav"))
        })
        .collect();
    paths.sort();
    paths
        .into_iter()
        .take(limit)
        .filter_map(|p| load_clip_opt(&p))
        .collect()
}

fn load_dat_clip(dat: Option<(&[u8], &DatArchive)>, path_suffix: &str) -> Option<Arc<AudioClip>> {
    let (blob, arc) = dat?;
    let entry = arc.find_by_path_suffix(path_suffix)?;
    let bytes = arc.entry_bytes(blob, entry)?;
    if path_suffix.to_ascii_lowercase().ends_with(".ogg") {
        decode_ogg(bytes).ok().map(Arc::new)
    } else {
        decode_wav(bytes).ok().map(Arc::new)
    }
}

fn load_dat_wav_dir(
    dat: Option<(&[u8], &DatArchive)>,
    dir_suffix: &str,
    limit: usize,
) -> Vec<Arc<AudioClip>> {
    let Some((blob, arc)) = dat else {
        return Vec::new();
    };
    arc.files_in_dir(dir_suffix, ".wav")
        .into_iter()
        .take(limit)
        .filter_map(|e| arc.entry_bytes(blob, e).and_then(|b| decode_wav(b).ok()))
        .map(Arc::new)
        .collect()
}

/// Loads looping environment/water/scrape/wind/crowd/music & `IMPACT::GRUS` wheelhouse ping clips
/// from `Audio/`, `Audio/Sound.ini`, and `audio.dat`.
///
/// Provenance: rbr_sse_non4gb:0x004aae10, rbr_sse_non4gb:0x004b4760, rbr_sse_non4gb:0x004d6cb0, rbr_sse_non4gb:0x004d7330
fn load_ambient_clips(game_root: &Path, dat: Option<(&[u8], &DatArchive)>) -> AmbientAudioClips {
    let water_normal = load_clip_opt(&game_root.join("Audio/Surfaces/Normal/normwater.wav"))
        .or_else(|| load_dat_clip(dat, "surfaces/normal/water.wav"));
    let water_skid = load_clip_opt(&game_root.join("Audio/Surfaces/Skid/skidwater.wav"))
        .or_else(|| load_dat_clip(dat, "surfaces/skid/skidwater.wav"));
    let wall_scrape = load_dat_clip(dat, "impact/addon/skrynkel.wav")
        .or_else(|| load_dat_clip(dat, "impact/addon/bend.wav"));
    let wind = load_dat_clip(dat, "ambient/wind.wav");
    let crowd = load_dat_clip(dat, "ambient/crowd.wav");
    let gravel_pings = load_dat_wav_dir(dat, "impact/grus", 20);
    let music_cfg = SoundMusicConfig::load_from_game_root(game_root);
    let fe_suffix = music_cfg
        .frontend_track
        .strip_prefix("Audio/")
        .or_else(|| music_cfg.frontend_track.strip_prefix("audio/"))
        .unwrap_or(&music_cfg.frontend_track);
    let sp_suffix = music_cfg
        .service_park_track
        .strip_prefix("Audio/")
        .or_else(|| music_cfg.service_park_track.strip_prefix("audio/"))
        .unwrap_or(&music_cfg.service_park_track);
    let music_frontend = load_clip_opt(&game_root.join(&music_cfg.frontend_track))
        .or_else(|| load_dat_clip(dat, fe_suffix))
        .or_else(|| load_dat_clip(dat, "music/ba.ogg"));
    let music_service_park = load_clip_opt(&game_root.join(&music_cfg.service_park_track))
        .or_else(|| load_dat_clip(dat, sp_suffix))
        .or_else(|| load_dat_clip(dat, "music/sp.ogg"));
    AmbientAudioClips {
        water_normal,
        water_skid,
        wall_scrape,
        wind,
        crowd,
        gravel_pings,
        music_frontend,
        music_service_park,
    }
}

fn load_sfx_bank(
    game_root: &Path,
    dat: Option<(&[u8], &DatArchive)>,
    sample_rate: u32,
) -> SfxBank {
    let countdown = [
        load_clip_opt(&game_root.join("Audio/Game/Go.wav")),
        load_clip_opt(&game_root.join("Audio/Game/One.wav")),
        load_clip_opt(&game_root.join("Audio/Game/Two.wav")),
        load_clip_opt(&game_root.join("Audio/Game/Three.wav")),
    ];
    let dogring = load_wav_dir(&game_root.join("Audio/Cars/Effects/Dogring"), 8);
    let mut bov = Vec::new();
    for name in ["BlowOffValve.wav", "BlowOffValve2.wav"] {
        if let Some(c) = load_clip_opt(&game_root.join("Audio/Cars/Effects").join(name)) {
            bov.push(c);
        }
    }
    let mut bangs = load_wav_dir(&game_root.join("Audio/Cars/Effects/Bang"), 6);
    if bangs.is_empty() {
        bangs = load_wav_dir(&game_root.join("Audio/Cars/Effects/PopsNew"), 6);
    }

    let mut impacts_shatter = load_wav_dir(&game_root.join("Audio/Impact/Shatter"), 8);
    if impacts_shatter.is_empty() {
        impacts_shatter = load_dat_wav_dir(dat, "impact/shatter", 4);
    }
    let impacts_heavy = load_dat_wav_dir(dat, "impact/heavy", 10);
    let impacts_medium = load_dat_wav_dir(dat, "impact/medium", 8);
    let mut impacts_soft = load_dat_wav_dir(dat, "impact/softmet", 6);
    if impacts_soft.is_empty() {
        impacts_soft = load_dat_wav_dir(dat, "impact/soft", 4);
    }
    let impacts_branch = load_dat_wav_dir(dat, "impact/branch", 4);
    let impacts_offroad = load_dat_wav_dir(dat, "impact/offroad", 6);

    let wiper_up = load_dat_clip(dat, "cars/effects/wiperup.wav");
    let wiper_down = load_dat_clip(dat, "cars/effects/wiperdwn.wav");
    let wiper_eng = load_dat_clip(dat, "cars/effects/wipereng.wav");
    let water_splash = load_clip_opt(&game_root.join("Audio/Surfaces/Skid/skidwater.wav"))
        .or_else(|| load_dat_clip(dat, "surfaces/normal/water.wav"));
    let crowd_cheer = load_dat_clip(dat, "ambient/crowd.wav");
    let ui_cursor_up = load_clip_opt(&game_root.join("Audio/Frontend/CrsrUp.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/crsrup.wav"))
        .unwrap_or_else(|| Arc::new(AudioClip::synth_chime(sample_rate, &[780.0], 0.06)));
    let ui_cursor_down = load_clip_opt(&game_root.join("Audio/Frontend/CrsrDown.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/crsrdown.wav"))
        .unwrap_or_else(|| Arc::new(AudioClip::synth_chime(sample_rate, &[640.0], 0.06)));
    let ui_confirm = load_clip_opt(&game_root.join("Audio/Frontend/MenuNext.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/menunext.wav"))
        .unwrap_or_else(|| Arc::new(AudioClip::synth_chime(sample_rate, &[580.0, 880.0], 0.12)));
    let ui_back = load_clip_opt(&game_root.join("Audio/Frontend/MenuPrev.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/menuprev.wav"))
        .unwrap_or_else(|| Arc::new(AudioClip::synth_chime(sample_rate, &[660.0, 440.0], 0.12)));
    let ui_error = load_clip_opt(&game_root.join("Audio/Frontend/Error.wav"))
        .or_else(|| load_dat_clip(dat, "frontend/error.wav"))
        .unwrap_or_else(|| Arc::new(AudioClip::synth_chime(sample_rate, &[240.0, 190.0], 0.18)));

    SfxBank {
        countdown,
        dogring,
        bov,
        bangs,
        impacts_heavy,
        impacts_medium,
        impacts_soft,
        impacts_branch,
        impacts_offroad,
        impacts_shatter,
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

fn open_cpal_stream(
    mut mixer: MixerState,
    shared_params: Arc<AtomicVehicleParams>,
    commands: Arc<Mutex<Vec<AudioCommand>>>,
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
    mixer.sample_rate = sample_rate as f32;

    let err_fn = |err| eprintln!("cpal audio stream error: {err}");

    let stream_res = match sample_format {
        SampleFormat::F32 => device.build_output_stream(
            &config,
            move |data: &mut [f32], _| {
                sync_mixer_inputs(&mut mixer, &shared_params, &commands);
                mixer.mix_interleaved(data, channels);
            },
            err_fn,
            None,
        ),
        SampleFormat::I16 => {
            let mut scratch = Vec::new();
            device.build_output_stream(
                &config,
                move |data: &mut [i16], _| {
                    scratch.resize(data.len(), 0.0);
                    sync_mixer_inputs(&mut mixer, &shared_params, &commands);
                    mixer.mix_interleaved(&mut scratch, channels);
                    for (dst, &src) in data.iter_mut().zip(scratch.iter()) {
                        *dst = (src.clamp(-1.0, 1.0) * f32::from(i16::MAX)) as i16;
                    }
                },
                err_fn,
                None,
            )
        }
        SampleFormat::U16 => {
            let mut scratch = Vec::new();
            device.build_output_stream(
                &config,
                move |data: &mut [u16], _| {
                    scratch.resize(data.len(), 0.0);
                    sync_mixer_inputs(&mut mixer, &shared_params, &commands);
                    mixer.mix_interleaved(&mut scratch, channels);
                    for (dst, &src) in data.iter_mut().zip(scratch.iter()) {
                        *dst = ((src.clamp(-1.0, 1.0) * 0.5 + 0.5) * f32::from(u16::MAX)) as u16;
                    }
                },
                err_fn,
                None,
            )
        }
        other => {
            return Err((
                AudioError::Device(format!("unsupported cpal sample format {other:?}")),
                Box::new(mixer),
            ));
        }
    };

    let stream = match stream_res {
        Ok(s) => s,
        Err(e) => {
            return Err((
                AudioError::Device(e.to_string()),
                Box::new(MixerState::new(
                    sample_rate as f32,
                    EngineSynth::load_for_car(Path::new(""), ""),
                    [None, None, None],
                    [None, None, None],
                )),
            ));
        }
    };

    if let Err(e) = stream.play() {
        return Err((
            AudioError::Device(e.to_string()),
            Box::new(MixerState::new(
                sample_rate as f32,
                EngineSynth::load_for_car(Path::new(""), ""),
                [None, None, None],
                [None, None, None],
            )),
        ));
    }
    Ok((stream, sample_rate))
}
